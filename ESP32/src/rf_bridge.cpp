/*
 * Radio protocol bridge. See rf_bridge.h and radio-protocol.md.
 *
 * Everything here runs in one task (the "rf" task), which owns the radio and the client
 * table, so nothing needs locking. The only other entry point is client_handler(),
 * which runs in the MQTT task and just copies each event onto this task's queue.
 */
#include "rf_bridge.h"

#include <stdarg.h>
#include <string.h>

#include "mqtt_task.h"
#include "radio.h"
#include "rf_proto.h"

#define LOG(fmt, ...) printf("[rf] " fmt "\n", ##__VA_ARGS__)

#define BRIDGE_SLOT         0       // The bridge's own session, for fault reports
#define EVENT_QUEUE_LEN     32
#define POLL_MS             10      // Longest wait for a frame before checking MQTT events
#define HEALTH_MS           60000   // Radio health check interval
#define RETRY_MIN_MS        350     // Downlink retry spacing, as the uplink back-off
#define RETRY_MAX_MS        700
#define BUSY_MIN_MS         20      // Channel busy: try again soon
#define BUSY_MAX_MS         100
#define MAX_INFLIGHT        8       // QoS 1 publishes in flight per client session
#define SESSION_KEEPALIVE_S 60
#define SESSION_RX_CAP      512     // Must hold the longest topic; payloads are cut to 56 anyway
#define SESSION_TX_CAP      256

// What a request's ref refers to: kind << 8 | idx
#define REF_PUB             1
#define REF_SUB             2
#define REF_UNSUB           3
#define REF(kind, idx)      ((uint32_t)(kind) << 8 | (idx))

// ---------------------------------------------------------------------------
// State

typedef struct {
  uint8_t idx;
  char *str;  // NULL = entry unused
} entry_t;

typedef struct {
  uint8_t sub_idx;
  uint8_t flags;    // RF_F_RETAINED, RF_F_TRUNC
  uint16_t pid;     // Broker packet ID to PUBACK after delivery; 0 = none
  uint8_t len;
  uint8_t data[RF_MAX_STR];
} dn_msg_t;

typedef struct {
  bool used;
  uint16_t id;
  uint16_t wake_ms;         // 0 = poll-only
  uint32_t last_heard_ms;   // Last valid frame from the client (for LRU)

  bool up_seq_valid;        // Duplicate detection for uplink frames
  uint8_t up_seq;
  uint8_t up_status;
  uint8_t dn_seq;           // Seq of the downlink message at the head of the queue

  entry_t topics[RF_MAX_TOPICS];
  entry_t subs[RF_MAX_SUBS];

  int8_t slot;              // Broker session, -1 = none
  uint8_t pubs_inflight;    // Uplink PUBLISHes waiting for PUBACK
  uint8_t sub_ops;          // SUBSCRIBE/UNSUBSCRIBE waiting for SUBACK/UNSUBACK

  dn_msg_t *queue[RF_MAX_QUEUE];
  uint8_t q_head, q_count;
  uint8_t attempts;         // Failed attempts at the head message
  uint32_t next_try_ms;     // Earliest next wake-up delivery attempt
  bool hold;                // Gave up waking it: wait for its next uplink
} client_t;

typedef struct {
  int8_t client;            // Index into clients[], -1 = slot free
  uint32_t gen;             // Distinguishes this session's events from an earlier one's
  bool connected_once;
} slot_t;

typedef struct {
  uint8_t slot;
  uint32_t gen;
  mqtt_ev_type_t type;
  mqtt_err_t err;
  uint32_t ref;
  uint16_t pid;
  uint8_t granted_qos;
  uint8_t qos;
  bool retain;
  bool truncated;
  uint8_t payload_len;
  uint8_t payload[RF_MAX_STR];
  char topic[];             // NUL-terminated (MQTT_EV_MESSAGE only)
} mqtt_ev_copy_t;

static client_t clients[RF_MAX_CLIENTS];
static slot_t slots[MQTT_MAX_SESSIONS];
static uint32_t next_gen = 1;
static QueueHandle_t evq;
static rf_bridge_cfg_t broker;

static const char *const type_names[] = {
  "HELLO", "TOPIC", "SUB", "UNSUB", "PUB", "PING", "ACK", "WAKE",
};

static const char *type_name(uint8_t type) {
  return type < 8 ? type_names[type] : "?";
}

static bool after(uint32_t now, uint32_t t) {
  return (int32_t)(now - t) >= 0;
}

// ---------------------------------------------------------------------------
// Fault reports

// Publish {"client":"xxxx","detail":"..."} on RF_FAULT_TOPIC<kind> via the bridge's session
static void fault(const char *kind, uint16_t id, const char *fmt, ...) {
  char detail[100], payload[160], topic[48];
  va_list ap;

  va_start(ap, fmt);
  vsnprintf(detail, sizeof detail, fmt, ap);
  va_end(ap);
  for (char *p = detail; *p; p++) {
    if (*p == '"' || *p == '\\' || (uint8_t)*p < 0x20) *p = '\'';  // Keep the JSON valid
  }
  LOG("fault %s: client %04X: %s", kind, id, detail);

  int n = snprintf(payload, sizeof payload, "{\"client\":\"%04X\",\"detail\":\"%s\"}", id, detail);
  snprintf(topic, sizeof topic, RF_FAULT_TOPIC "%s", kind);
  mqtt_publish(BRIDGE_SLOT, topic, payload, (size_t)n, 1, false, 0);
}

// ---------------------------------------------------------------------------
// Topics and filters

// Publish topic: non-empty, no wildcards, no NUL
static bool valid_topic(const uint8_t *s, size_t n) {
  if (n == 0) return false;
  for (size_t i = 0; i < n; i++) {
    if (s[i] == 0 || s[i] == '+' || s[i] == '#') return false;
  }
  return true;
}

// Topic filter (MQTT 3.1.1 section 4.7): '+' fills a whole level, '#' is the whole last level
static bool valid_filter(const uint8_t *s, size_t n) {
  if (n == 0) return false;
  for (size_t i = 0; i < n; i++) {
    uint8_t c = s[i];
    bool level_start = i == 0 || s[i - 1] == '/';
    if (c == 0) return false;
    if (c == '+' && !(level_start && (i == n - 1 || s[i + 1] == '/'))) return false;
    if (c == '#' && !(level_start && i == n - 1)) return false;
  }
  return true;
}

// Does topic match filter? '+' matches one level, '#' the remaining levels including
// none ("a/#" matches "a"). Topics starting with '$' don't match filters starting with
// a wildcard [MQTT-4.7.2-1]. filter must be valid.
static bool topic_match(const char *filter, const char *topic) {
  const char *f = filter, *t = topic;

  if (*t == '$' && (*f == '+' || *f == '#')) return false;
  for (;;) {
    if (*f == '#') return true;
    if (*f == '+') {
      while (*t && *t != '/') t++;
      f++;
    } else {
      while (*f && *f != '/' && *t && *t != '/') {
        if (*f++ != *t++) return false;
      }
      if ((*f && *f != '/') || (*t && *t != '/')) return false;  // Levels differ in length
    }
    // Both at the end of a level
    if (!*f && !*t) return true;
    if (!*f) return false;                                      // Topic has more levels
    if (!*t) return f[0] == '/' && f[1] == '#' && f[2] == '\0'; // "a/#" matches "a"
    f++;
    t++;
  }
}

static char *copy_str(const uint8_t *s, size_t n) {
  char *p = (char *)malloc(n + 1);
  if (p) {
    memcpy(p, s, n);
    p[n] = '\0';
  }
  return p;
}

static entry_t *find_entry(entry_t *tab, int n, uint8_t idx) {
  for (int i = 0; i < n; i++) {
    if (tab[i].str && tab[i].idx == idx) return &tab[i];
  }
  return NULL;
}

static entry_t *free_entry(entry_t *tab, int n) {
  for (int i = 0; i < n; i++) {
    if (!tab[i].str) return &tab[i];
  }
  return NULL;
}

// Is filter used by any subscription of c other than 'except'?
static bool filter_in_use(const client_t *c, const char *filter, const entry_t *except) {
  for (int i = 0; i < RF_MAX_SUBS; i++) {
    const entry_t *e = &c->subs[i];
    if (e != except && e->str && strcmp(e->str, filter) == 0) return true;
  }
  return false;
}

static bool has_subs(const client_t *c) {
  for (int i = 0; i < RF_MAX_SUBS; i++) {
    if (c->subs[i].str) return true;
  }
  return false;
}

// ---------------------------------------------------------------------------
// Clients and slots

static int find_client(uint16_t id) {
  for (int i = 0; i < RF_MAX_CLIENTS; i++) {
    if (clients[i].used && clients[i].id == id) return i;
  }
  return -1;
}

static void queue_pop(client_t *c) {
  free(c->queue[c->q_head]);
  c->queue[c->q_head] = NULL;
  c->q_head = (c->q_head + 1) % RF_MAX_QUEUE;
  c->q_count--;
}

static void close_slot(client_t *c) {
  if (c->slot < 0) return;
  mqtt_close(c->slot);  // Sends DISCONNECT; clean session, so the broker forgets it
  slots[c->slot].client = -1;
  slots[c->slot].gen = 0;
  c->slot = -1;
  c->pubs_inflight = 0;
  c->sub_ops = 0;
  for (int i = 0; i < c->q_count; i++) {
    c->queue[(c->q_head + i) % RF_MAX_QUEUE]->pid = 0;  // Those IDs belonged to that session
  }
}

// Drop everything held for a client: slot, topics, subscriptions, queued messages
static void clear_client(client_t *c) {
  close_slot(c);
  for (int i = 0; i < RF_MAX_TOPICS; i++) {
    free(c->topics[i].str);
    c->topics[i].str = NULL;
  }
  for (int i = 0; i < RF_MAX_SUBS; i++) {
    free(c->subs[i].str);
    c->subs[i].str = NULL;
  }
  while (c->q_count) queue_pop(c);
  c->q_head = 0;
  c->attempts = 0;
  c->hold = false;
  c->up_seq_valid = false;
  c->dn_seq = 0;
}

// Free the slot once (a) nothing is in transit to or from the broker and (b) the client
// has no subscriptions (radio-protocol.md, "Bridge side")
static void maybe_free_slot(client_t *c) {
  if (c->slot >= 0 && !c->pubs_inflight && !c->sub_ops && !c->q_count && !has_subs(c)) {
    close_slot(c);
  }
}

// Out of slots: a design fault, probably a dead subscriber. Evict the client heard from
// least recently, and forget it entirely, so its next frame gets UNKNOWN_CLIENT and it
// re-registers. Returns the freed slot, or -1.
static int evict_lru() {
  uint32_t now = millis();
  int victim = -1;
  for (int i = 0; i < RF_MAX_CLIENTS; i++) {
    const client_t *c = &clients[i];
    if (!c->used || c->slot < 0) continue;
    if (victim < 0 || now - c->last_heard_ms > now - clients[victim].last_heard_ms) victim = i;
  }
  if (victim < 0) return -1;

  client_t *c = &clients[victim];
  int slot = c->slot;
  fault("evicted", c->id, "out of broker slots; last heard %lu s ago, %u message(s) dropped",
        (unsigned long)((now - c->last_heard_ms) / 1000), c->q_count);
  clear_client(c);
  c->used = false;
  return slot;
}

static void client_handler(uint8_t slot, const mqtt_event_t *ev, void *user);

// The client's broker session, opened if needed. -1 if none could be had.
static int ensure_slot(client_t *c) {
  if (c->slot >= 0) return c->slot;

  int s = -1;
  for (int i = BRIDGE_SLOT + 1; i < MQTT_MAX_SESSIONS && s < 0; i++) {
    if (slots[i].client < 0) s = i;
  }
  if (s < 0) s = evict_lru();
  if (s < 0) return -1;

  char client_id[8];
  snprintf(client_id, sizeof client_id, "rf-%04x", c->id);
  mqtt_cfg_t cfg;
  memset(&cfg, 0, sizeof cfg);
  cfg.host = broker.host;
  cfg.port = broker.port;
  cfg.username = broker.username;
  cfg.password = broker.password;
  cfg.client_id = client_id;
  cfg.keepalive_s = SESSION_KEEPALIVE_S;
  cfg.clean_session = true;
  cfg.auto_puback = false;  // PUBACK only once the radio client has acknowledged
  cfg.rx_cap = SESSION_RX_CAP;
  cfg.tx_cap = SESSION_TX_CAP;
  cfg.max_inflight = MAX_INFLIGHT;

  uint32_t gen = next_gen++;
  if (mqtt_open(s, &cfg, client_handler, (void *)(uintptr_t)gen) != MQTT_OK) return -1;
  slots[s].client = (int8_t)(c - clients);
  slots[s].gen = gen;
  slots[s].connected_once = false;
  c->slot = (int8_t)s;
  return s;
}

// ---------------------------------------------------------------------------
// MQTT events (copied in the MQTT task, handled in the rf task)

// Runs in the MQTT task: copy the event and queue it. Must not block.
static void client_handler(uint8_t slot, const mqtt_event_t *ev, void *user) {
  bool msg = ev->type == MQTT_EV_MESSAGE;
  size_t tlen = msg ? ev->topic_len : 0;
  mqtt_ev_copy_t *e = (mqtt_ev_copy_t *)malloc(sizeof(*e) + tlen + 1);

  if (e) {
    e->slot = slot;
    e->gen = (uint32_t)(uintptr_t)user;
    e->type = ev->type;
    e->err = ev->err;
    e->ref = ev->ref;
    e->pid = ev->pid;
    e->granted_qos = ev->granted_qos;
    e->qos = ev->qos;
    e->retain = ev->retain;
    e->truncated = false;
    e->payload_len = 0;
    e->topic[0] = '\0';
    if (msg) {
      size_t n = ev->payload_len;
      if (ev->truncated || n > RF_MAX_STR) {
        e->truncated = true;
        if (n > RF_MAX_STR) n = RF_MAX_STR;
      }
      memcpy(e->payload, ev->payload, n);
      e->payload_len = (uint8_t)n;
      memcpy(e->topic, ev->topic, tlen);
      e->topic[tlen] = '\0';
    }
    if (xQueueSend(evq, &e, 0) == pdTRUE) return;
    free(e);
  }
  // Couldn't pass it on. A message is acknowledged anyway, so the broker isn't left
  // waiting on it; it is lost.
  printf("[rf] slot %u: event %d dropped (queue full or no memory)\n", slot, ev->type);
  if (msg && ev->qos) mqtt_puback(slot, ev->pid);
}

static void handle_message(client_t *c, mqtt_ev_copy_t *e) {
  // First matching subscription, lowest idx
  const entry_t *match = NULL;
  for (int i = 0; i < RF_MAX_SUBS; i++) {
    const entry_t *s = &c->subs[i];
    if (s->str && (!match || s->idx < match->idx) && topic_match(s->str, e->topic)) match = s;
  }
  if (!match) {  // E.g. arrived just after an UNSUB
    if (e->qos) mqtt_puback(e->slot, e->pid);
    return;
  }
  if (c->q_count == RF_MAX_QUEUE) {
    fault("dropped", c->id, "queue full, message on %s lost", e->topic);
    if (e->qos) mqtt_puback(e->slot, e->pid);
    return;
  }
  dn_msg_t *m = (dn_msg_t *)malloc(sizeof(dn_msg_t));
  if (!m) {
    fault("dropped", c->id, "no memory, message on %s lost", e->topic);
    if (e->qos) mqtt_puback(e->slot, e->pid);
    return;
  }
  if (e->truncated) fault("truncated", c->id, "message on %s cut to %d bytes", e->topic, RF_MAX_STR);

  m->sub_idx = match->idx;
  m->flags = (e->retain ? RF_F_RETAINED : 0) | (e->truncated ? RF_F_TRUNC : 0);
  m->pid = e->qos ? e->pid : 0;
  m->len = e->payload_len;
  memcpy(m->data, e->payload, m->len);
  c->queue[(c->q_head + c->q_count) % RF_MAX_QUEUE] = m;
  if (c->q_count++ == 0) {
    c->attempts = 0;
    c->next_try_ms = millis();
  }
}

static void handle_mqtt(mqtt_ev_copy_t *e) {
  if (e->slot == BRIDGE_SLOT || e->slot >= MQTT_MAX_SESSIONS) return;
  slot_t *s = &slots[e->slot];
  if (s->client < 0 || s->gen != e->gen) return;  // From a session since closed
  client_t *c = &clients[s->client];
  uint8_t kind = (uint8_t)(e->ref >> 8), idx = (uint8_t)e->ref;
  entry_t *sub;

  switch (e->type) {
    case MQTT_EV_CONNECTED:
      // Clean session: after a reconnect the broker has forgotten the subscriptions.
      // (On the first connect they're still in flight and go out anyway.)
      if (s->connected_once) {
        for (int i = 0; i < RF_MAX_SUBS; i++) {
          if (c->subs[i].str &&
              mqtt_subscribe(c->slot, c->subs[i].str, 1, REF(REF_SUB, c->subs[i].idx)) == MQTT_OK) {
            c->sub_ops++;
          }
        }
      }
      s->connected_once = true;
      break;

    case MQTT_EV_DISCONNECTED:
      // Unacknowledged broker messages: their packet IDs belong to the lost connection
      for (int i = 0; i < c->q_count; i++) c->queue[(c->q_head + i) % RF_MAX_QUEUE]->pid = 0;
      break;

    case MQTT_EV_MESSAGE:
      handle_message(c, e);
      break;

    case MQTT_EV_PUBACK:
      if (c->pubs_inflight) c->pubs_inflight--;
      maybe_free_slot(c);
      break;

    case MQTT_EV_SUBACK:
      if (c->sub_ops) c->sub_ops--;
      if (e->granted_qos == 0x80) {
        sub = find_entry(c->subs, RF_MAX_SUBS, idx);
        fault("subscribe", c->id, "broker refused subscription %u (%s)", idx, sub ? sub->str : "?");
        if (sub) {
          free(sub->str);
          sub->str = NULL;
        }
      }
      maybe_free_slot(c);
      break;

    case MQTT_EV_UNSUBACK:
      if (c->sub_ops) c->sub_ops--;
      maybe_free_slot(c);
      break;

    case MQTT_EV_REJECTED:
      if (kind == REF_PUB) {
        if (c->pubs_inflight) c->pubs_inflight--;
        fault("dropped", c->id, "publish on topic %u rejected: %s", idx, mqtt_err_str(e->err));
      } else if (kind == REF_SUB || kind == REF_UNSUB) {
        if (c->sub_ops) c->sub_ops--;
        fault("subscribe", c->id, "%s %u rejected: %s", kind == REF_SUB ? "subscribe" : "unsubscribe",
              idx, mqtt_err_str(e->err));
      }
      maybe_free_slot(c);
      break;
  }
}

// ---------------------------------------------------------------------------
// Downlink

static void send_ack(uint16_t id, uint8_t seq, uint8_t status, bool pending) {
  uint8_t f[RF_HDR_LEN + 1];
  rf_header(f, id, RF_ACK, RF_F_DN | (pending ? RF_F_PENDING : 0), seq);
  f[4] = status;
  radio_err_t err = radio_send(f, sizeof f, 0, false);  // No CCA: the client is waiting now
  if (err != RADIO_OK) LOG("%04X ACK not sent: %s", id, radio_err_str(err));
}

// Wait up to RF_ACK_WAIT_MS for the client's ACK of downlink seq. Other frames that
// arrive meanwhile are dropped unanswered; their senders retry after their back-off.
static bool wait_ack(uint16_t id, uint8_t seq, uint8_t *status) {
  uint32_t start = millis();
  radio_frame_t f;

  for (;;) {
    uint32_t elapsed = millis() - start;
    if (elapsed >= RF_ACK_WAIT_MS) return false;
    if (!radio_receive(&f, RF_ACK_WAIT_MS - elapsed)) continue;
    const uint8_t *d = f.data;
    if (f.len >= RF_HDR_LEN + 1 && !(rf_flags(d) & RF_F_DN) && rf_type(d) == RF_ACK &&
        rf_id(d) == id && d[3] == seq) {
      *status = d[4];
      return true;
    }
    LOG("%04X frame ignored while waiting for an ACK", rf_id(d));
  }
}

static void attempt_failed(client_t *c) {
  if (++c->attempts >= RF_DN_ATTEMPTS || c->wake_ms == 0) {
    c->hold = true;
    fault("delivery", c->id, "no ACK after %u attempt(s); %u message(s) held until the client transmits",
          c->attempts, c->q_count);
  } else {
    c->next_try_ms = millis() + (uint32_t)random(RETRY_MIN_MS, RETRY_MAX_MS + 1);
  }
}

// Send the client's queued messages, stop-and-wait, in order. wake: the client is
// asleep, so the first message needs a wake-up; after an ACK to a PUB with MORE (or to
// our ACK with PENDING) it is in RX and the next goes straight away.
static void deliver(client_t *c, bool wake) {
  while (c->used && c->q_count) {
    dn_msg_t *m = c->queue[c->q_head];
    uint8_t f[RF_MAX_FRAME];
    uint8_t flags = RF_F_DN | m->flags | (c->q_count > 1 ? RF_F_MORE : 0);

    rf_header(f, c->id, RF_PUB, flags, c->dn_seq);
    f[RF_HDR_LEN] = m->sub_idx;
    memcpy(f + RF_HDR_LEN + 1, m->data, m->len);

    radio_err_t err = radio_send(f, (uint8_t)(RF_HDR_LEN + 1 + m->len),
                                 wake ? c->wake_ms + RF_WAKE_EXTRA_MS : 0, wake);
    if (err == RADIO_ERR_CHANNEL_BUSY) {  // Nothing sent: not an attempt
      c->next_try_ms = millis() + (uint32_t)random(BUSY_MIN_MS, BUSY_MAX_MS + 1);
      return;
    }

    uint8_t status;
    if (err != RADIO_OK || !wait_ack(c->id, c->dn_seq, &status)) {
      LOG("%04X PUB seq %u: %s", c->id, c->dn_seq, err != RADIO_OK ? radio_err_str(err) : "no ACK");
      attempt_failed(c);
      return;
    }
    if (status == RF_ST_BUSY) {  // Client can't take it now; same message, same seq, later
      c->next_try_ms = millis() + (uint32_t)random(RETRY_MIN_MS, RETRY_MAX_MS + 1);
      return;
    }

    // Delivered. Any other status means the client refused it: it's finished either way.
    LOG("%04X PUB seq %u sub %u, %u bytes: %s", c->id, c->dn_seq, m->sub_idx, m->len,
        status == RF_ST_OK ? "delivered" : "refused");
    if (status != RF_ST_OK) fault("delivery", c->id, "client refused message (status %u)", status);
    if (m->pid && c->slot >= 0) mqtt_puback(c->slot, m->pid);
    queue_pop(c);
    c->dn_seq++;
    c->attempts = 0;
    wake = false;
  }
  maybe_free_slot(c);
}

// Wake-up deliveries that are due, one client per call
static void run_downlinks() {
  static int next = 0;
  uint32_t now = millis();

  for (int n = 0; n < RF_MAX_CLIENTS; n++) {
    client_t *c = &clients[(next + n) % RF_MAX_CLIENTS];
    if (c->used && c->q_count && !c->hold && c->wake_ms && after(now, c->next_try_ms)) {
      next = (next + n + 1) % RF_MAX_CLIENTS;
      deliver(c, true);
      return;
    }
  }
}

// ---------------------------------------------------------------------------
// Uplink

// HELLO: (re)register the client. Returns its index, or -1 with *status set.
static int hello(uint16_t id, const uint8_t *body, uint8_t blen, uint8_t *status) {
  if (blen < 3 || body[0] != RF_PROTO_VERSION) {
    *status = RF_ST_REJECTED;
    return -1;
  }
  int ci = find_client(id);
  if (ci < 0) {
    // A free entry, else the least recently heard client with no slot and nothing queued
    uint32_t now = millis();
    for (int i = 0; i < RF_MAX_CLIENTS; i++) {
      const client_t *c = &clients[i];
      if (!c->used) {
        ci = i;
        break;
      }
      if (c->slot < 0 && !c->q_count &&
          (ci < 0 || now - c->last_heard_ms > now - clients[ci].last_heard_ms)) {
        ci = i;
      }
    }
    if (ci < 0) {
      *status = RF_ST_BUSY;
      return -1;
    }
  }
  client_t *c = &clients[ci];
  if (c->used) clear_client(c);
  c->used = true;
  c->id = id;
  c->wake_ms = (uint16_t)((body[1] << 8) | body[2]);
  c->dn_seq = 0;
  *status = RF_ST_OK;
  LOG("%04X HELLO, wake %u ms", id, c->wake_ms);
  return ci;
}

static uint8_t do_topic(client_t *c, const uint8_t *body, uint8_t blen) {
  if (blen < 2 || !valid_topic(body + 1, blen - 1)) return RF_ST_REJECTED;
  entry_t *e = find_entry(c->topics, RF_MAX_TOPICS, body[0]);
  if (!e) e = free_entry(c->topics, RF_MAX_TOPICS);
  if (!e) return RF_ST_REJECTED;  // Per-client limit
  char *s = copy_str(body + 1, blen - 1);
  if (!s) return RF_ST_BUSY;
  free(e->str);
  e->idx = body[0];
  e->str = s;
  LOG("%04X TOPIC %u = %s", c->id, e->idx, s);
  return RF_ST_OK;
}

static uint8_t do_sub(client_t *c, const uint8_t *body, uint8_t blen) {
  if (blen < 2 || !valid_filter(body + 1, blen - 1)) return RF_ST_REJECTED;
  uint8_t idx = body[0];
  entry_t *e = find_entry(c->subs, RF_MAX_SUBS, idx);
  if (e && strlen(e->str) == (size_t)(blen - 1) && memcmp(e->str, body + 1, blen - 1) == 0) {
    return RF_ST_OK;  // Already subscribed
  }
  if (!e && !free_entry(c->subs, RF_MAX_SUBS)) return RF_ST_REJECTED;  // Per-client limit

  char *s = copy_str(body + 1, blen - 1);
  if (!s) return RF_ST_BUSY;
  int slot = ensure_slot(c);
  if (slot < 0 || mqtt_subscribe(slot, s, 1, REF(REF_SUB, idx)) != MQTT_OK) {
    free(s);
    return RF_ST_BUSY;
  }
  c->sub_ops++;
  if (e) {  // Replacing this idx's filter: drop the old one at the broker if unused
    if (!filter_in_use(c, e->str, e) && mqtt_unsubscribe(slot, e->str, REF(REF_UNSUB, idx)) == MQTT_OK) {
      c->sub_ops++;
    }
    free(e->str);
  } else {
    e = free_entry(c->subs, RF_MAX_SUBS);
  }
  e->idx = idx;
  e->str = s;
  LOG("%04X SUB %u = %s", c->id, idx, s);
  return RF_ST_OK;
}

static uint8_t do_unsub(client_t *c, const uint8_t *body, uint8_t blen) {
  if (blen < 1) return RF_ST_REJECTED;
  entry_t *e = find_entry(c->subs, RF_MAX_SUBS, body[0]);
  if (!e) return RF_ST_UNKNOWN_IDX;
  if (c->slot >= 0 && !filter_in_use(c, e->str, e) &&
      mqtt_unsubscribe(c->slot, e->str, REF(REF_UNSUB, e->idx)) == MQTT_OK) {
    c->sub_ops++;
  }
  LOG("%04X UNSUB %u (%s)", c->id, e->idx, e->str);
  free(e->str);
  e->str = NULL;
  maybe_free_slot(c);
  return RF_ST_OK;
}

static uint8_t do_pub(client_t *c, uint8_t flags, const uint8_t *body, uint8_t blen) {
  if (blen < 1) return RF_ST_REJECTED;
  const entry_t *t = find_entry(c->topics, RF_MAX_TOPICS, body[0]);
  if (!t) return RF_ST_UNKNOWN_IDX;
  if (c->pubs_inflight >= MAX_INFLIGHT) return RF_ST_BUSY;
  int slot = ensure_slot(c);
  if (slot < 0) return RF_ST_BUSY;
  if (mqtt_publish(slot, t->str, body + 1, blen - 1, 1, (flags & RF_F_RETAIN) != 0,
                   REF(REF_PUB, t->idx)) != MQTT_OK) {
    maybe_free_slot(c);
    return RF_ST_BUSY;
  }
  c->pubs_inflight++;
  LOG("%04X PUB %s, %u bytes", c->id, t->str, blen - 1);
  return RF_ST_OK;
}

static void handle_uplink(const radio_frame_t *f) {
  const uint8_t *d = f->data;
  if (f->len < RF_HDR_LEN || (rf_flags(d) & RF_F_DN)) return;  // Not from a client
  uint16_t id = rf_id(d);
  if (id == RF_ID_RESERVED_LO || id == RF_ID_RESERVED_HI) return;

  uint8_t type = rf_type(d), flags = rf_flags(d), seq = d[3];
  const uint8_t *body = d + RF_HDR_LEN;
  uint8_t blen = f->len - RF_HDR_LEN;
  uint8_t status;
  int ci;

  if (type == RF_ACK) return;  // Late ACK for a delivery attempt already given up

  if (type == RF_HELLO) {
    // Always processed, even when repeated: it resets the client, and a repeat can only
    // come before the client has sent anything else (stop-and-wait).
    ci = hello(id, body, blen, &status);
    if (ci >= 0) {
      clients[ci].up_seq_valid = true;
      clients[ci].up_seq = seq;
      clients[ci].up_status = status;
    }
  } else {
    ci = find_client(id);
    if (ci < 0) {
      LOG("%04X %s from unknown client", id, type_name(type));
      send_ack(id, seq, RF_ST_UNKNOWN_CLIENT, false);
      return;
    }
    client_t *c = &clients[ci];
    if (c->up_seq_valid && c->up_seq == seq) {
      status = c->up_status;  // Duplicate (our ACK was lost): ACK again, don't repeat it
      LOG("%04X %s seq %u repeated", id, type_name(type), seq);
    } else {
      switch (type) {
        case RF_TOPIC: status = do_topic(c, body, blen); break;
        case RF_SUB: status = do_sub(c, body, blen); break;
        case RF_UNSUB: status = do_unsub(c, body, blen); break;
        case RF_PUB: status = do_pub(c, flags, body, blen); break;
        case RF_PING: status = RF_ST_OK; break;
        default: status = RF_ST_REJECTED; break;
      }
      // BUSY means not processed, so a retry with the same seq must be processed then
      c->up_seq_valid = status != RF_ST_BUSY;
      c->up_seq = seq;
      c->up_status = status;
    }
  }

  client_t *c = ci >= 0 ? &clients[ci] : NULL;
  if (c) {
    c->last_heard_ms = millis();
    c->hold = false;  // It's awake: held messages go now, via PENDING
    c->attempts = 0;
  }
  bool pending = c && c->q_count;
  if (status != RF_ST_OK) LOG("%04X %s seq %u: status %u", id, type_name(type), seq, status);
  send_ack(id, seq, status, pending);
  if (pending) deliver(c, false);  // The client stays in RX after an ACK with PENDING
}

// ---------------------------------------------------------------------------
// Task

static void check_radio() {
  radio_health_t h;
  if (radio_health(&h) == RADIO_OK) return;
  fault("radio", 0, "health check failed: %s (state %s, %u register(s) wrong); reinitialising",
        radio_err_str(h.err), radio_state_str(h.marcstate), h.mismatches);
  radio_err_t err = radio_init();
  if (err != RADIO_OK) fault("radio", 0, "reinitialisation failed: %s", radio_err_str(err));
  radio_listen();
}

static void rf_task(void *arg) {
  (void)arg;
  uint32_t last_health = millis();
  radio_frame_t f;

  radio_listen();
  LOG("listening");
  for (;;) {
    mqtt_ev_copy_t *e;
    while (xQueueReceive(evq, &e, 0) == pdTRUE) {
      handle_mqtt(e);
      free(e);
    }
    if (radio_receive(&f, POLL_MS)) handle_uplink(&f);
    run_downlinks();
    if (millis() - last_health >= HEALTH_MS) {
      last_health = millis();
      check_radio();
    }
  }
}

static const char *dup_or_null(const char *s) {
  return s ? strdup(s) : NULL;
}

bool rf_bridge_start(const rf_bridge_cfg_t *cfg) {
  if (evq) return true;
  broker.host = dup_or_null(cfg->host);
  broker.port = cfg->port;
  broker.username = dup_or_null(cfg->username);
  broker.password = dup_or_null(cfg->password);
  for (int i = 0; i < MQTT_MAX_SESSIONS; i++) slots[i].client = -1;
  for (int i = 0; i < RF_MAX_CLIENTS; i++) clients[i].slot = -1;

  evq = xQueueCreate(EVENT_QUEUE_LEN, sizeof(mqtt_ev_copy_t *));
  if (!evq) return false;
  return xTaskCreatePinnedToCore(rf_task, "rf", RF_TASK_STACK, NULL, RF_TASK_PRIORITY, NULL,
                                 RF_TASK_CORE) == pdPASS;
}
