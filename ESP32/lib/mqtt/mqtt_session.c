/*
 * Non-blocking MQTT 3.1.1 client session. See mqtt_session.h.
 */
#include "mqtt_session.h"

#include <errno.h>
#include <fcntl.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <unistd.h>

#if defined(ESP_PLATFORM) || defined(ESP32)
#include "lwip/netdb.h"
#include "lwip/sockets.h"
#else
#include <arpa/inet.h>
#include <netdb.h>
#include <netinet/in.h>
#include <netinet/tcp.h>
#include <sys/socket.h>
#endif

#include "mqtt_codec.h"

#ifndef MSG_NOSIGNAL
#define MSG_NOSIGNAL 0
#endif

#ifndef MQTT_LOG
#define MQTT_LOG(fmt, ...) printf("[mqtt %s] " fmt "\n", s->cfg.client_id, ##__VA_ARGS__)
#endif

#define DEFAULT_KEEPALIVE_S 60
#define DEFAULT_BUF 1024
#define MIN_BUF 128
#define DEFAULT_INFLIGHT 8
#define ACK_QUEUE 32       // pending PUBACKs to send
#define MAX_RECV_PER_POLL 8

typedef enum {
  ST_IDLE,          // not yet started
  ST_CONNECTING,    // TCP connect in progress
  ST_WAIT_CONNACK,  // CONNECT sent
  ST_UP,
  ST_BACKOFF,       // waiting to reconnect
  ST_STOPPED,
} state_t;

typedef struct {
  uint8_t *pkt;     // encoded packet; NULL = free slot
  uint16_t len;
  uint16_t pid;
  uint8_t type;     // MQTT_PUBLISH, MQTT_SUBSCRIBE or MQTT_UNSUBSCRIBE
  bool sent;        // written on the current connection
  bool ever_sent;   // written on any connection (PUBLISH gets DUP on resend)
  uint32_t ref;
  uint32_t seq;     // creation order, so resends keep the original order
} inflight_t;

struct mqtt_session {
  mqtt_cfg_t cfg;   // strings point to the copies below
  char *host, *client_id, *username, *password, *will_topic;
  uint8_t *will_payload;
  mqtt_event_cb_t cb;
  void *user;

  state_t st;
  int fd;
  uint32_t now;
  uint32_t deadline;      // connect timeout or end of back-off
  uint32_t backoff_ms;
  bool addr_ok;
  struct sockaddr_in addr;

  uint32_t last_tx;       // last packet queued (keep-alive)
  uint32_t last_tx_progress;
  bool ping_out;
  uint32_t ping_sent;

  uint8_t *rx;
  size_t rx_len;
  size_t rx_total;        // oversize packet: declared size
  size_t rx_skip;         // oversize packet: bytes still to discard

  uint8_t *tx;
  size_t tx_len;

  inflight_t *inflight;
  uint32_t seq;
  uint16_t next_pid;

  uint16_t acks[ACK_QUEUE];  // ring of PUBACK packet IDs waiting for tx space
  uint8_t ack_head, ack_count;
};

// ---------------------------------------------------------------------------
// Helpers

static bool after(uint32_t now, uint32_t t) {
  return (int32_t)(now - t) >= 0;
}

static char *dup_str(const char *src, bool *ok) {
  if (!src) return NULL;
  char *d = (char *)malloc(strlen(src) + 1);
  if (d) {
    strcpy(d, src);
  } else {
    *ok = false;
  }
  return d;
}

static void emit(mqtt_session_t *s, mqtt_event_t *ev) {
  if (s->cb) s->cb(s, ev, s->user);
}

static bool tx_append(mqtt_session_t *s, const uint8_t *data, size_t len) {
  if (s->tx_len + len > s->cfg.tx_cap) return false;
  memcpy(s->tx + s->tx_len, data, len);
  s->tx_len += len;
  s->last_tx = s->now;
  return true;
}

static void close_socket(mqtt_session_t *s) {
  if (s->fd >= 0) {
    close(s->fd);
    s->fd = -1;
  }
}

// Drop the connection and schedule a reconnect
static void fail(mqtt_session_t *s, mqtt_err_t err, uint8_t connack_code) {
  mqtt_event_t ev;

  if (s->st == ST_CONNECTING) s->addr_ok = false;  // re-resolve next time
  close_socket(s);
  s->st = ST_BACKOFF;
  s->deadline = s->now + s->backoff_ms;
  MQTT_LOG("disconnected: %s%s, retry in %u ms", mqtt_err_str(err),
           err == MQTT_ERR_REFUSED ? " by broker" : "", (unsigned)s->backoff_ms);
  s->backoff_ms *= 2;
  if (s->backoff_ms > MQTT_BACKOFF_MAX_MS) s->backoff_ms = MQTT_BACKOFF_MAX_MS;

  memset(&ev, 0, sizeof(ev));
  ev.type = MQTT_EV_DISCONNECTED;
  ev.err = err;
  ev.connack_code = connack_code;
  emit(s, &ev);
}

static inflight_t *find_inflight(mqtt_session_t *s, uint8_t type, uint16_t pid) {
  for (unsigned i = 0; i < s->cfg.max_inflight; i++) {
    inflight_t *f = &s->inflight[i];
    if (f->pkt && f->pid == pid && f->type == type) return f;
  }
  return NULL;
}

static void free_inflight(inflight_t *f) {
  free(f->pkt);
  memset(f, 0, sizeof(*f));
}

static uint16_t alloc_pid(mqtt_session_t *s) {
  for (;;) {
    if (++s->next_pid == 0) s->next_pid = 1;
    bool used = false;
    for (unsigned i = 0; i < s->cfg.max_inflight; i++) {
      if (s->inflight[i].pkt && s->inflight[i].pid == s->next_pid) used = true;
    }
    if (!used) return s->next_pid;
  }
}

static bool queue_ack(mqtt_session_t *s, uint16_t pid) {
  if (s->ack_count == ACK_QUEUE) return false;
  s->acks[(s->ack_head + s->ack_count) % ACK_QUEUE] = pid;
  s->ack_count++;
  return true;
}

// ---------------------------------------------------------------------------
// Connection

static void send_connect(mqtt_session_t *s) {
  mqtt_connect_t c;
  size_t n;

  memset(&c, 0, sizeof(c));
  c.client_id = s->cfg.client_id;
  c.username = s->cfg.username;
  c.password = s->cfg.password;
  c.will_topic = s->cfg.will_topic;
  c.will_payload = s->cfg.will_payload;
  c.will_len = s->cfg.will_len;
  c.will_qos = s->cfg.will_qos;
  c.will_retain = s->cfg.will_retain;
  c.keepalive_s = s->cfg.keepalive_s;
  c.clean_session = s->cfg.clean_session;

  n = mqtt_enc_connect(s->tx, s->cfg.tx_cap, &c);  // tx is empty after start_connect()
  if (n == 0) {
    MQTT_LOG("CONNECT does not fit in tx buffer");
    fail(s, MQTT_ERR_TOO_BIG, 0);
    return;
  }
  s->tx_len = n;
  s->last_tx = s->last_tx_progress = s->now;
  s->st = ST_WAIT_CONNACK;
}

static bool resolve(mqtt_session_t *s) {
  struct addrinfo hints, *res = NULL;
  char port[6];

  memset(&hints, 0, sizeof(hints));
  hints.ai_family = AF_INET;
  hints.ai_socktype = SOCK_STREAM;
  snprintf(port, sizeof(port), "%u", (unsigned)s->cfg.port);
  if (getaddrinfo(s->cfg.host, port, &hints, &res) != 0 || res == NULL) return false;
  memcpy(&s->addr, res->ai_addr, sizeof(s->addr));
  freeaddrinfo(res);
  s->addr_ok = true;
  return true;
}

static void start_connect(mqtt_session_t *s) {
  int one = 1;

  s->rx_len = s->rx_total = s->rx_skip = 0;
  s->tx_len = 0;
  s->ack_count = 0;  // the broker redelivers unacknowledged messages
  s->ping_out = false;
  for (unsigned i = 0; i < s->cfg.max_inflight; i++) s->inflight[i].sent = false;
  s->st = ST_CONNECTING;
  s->deadline = s->now + MQTT_CONNECT_TIMEOUT_MS;

  if (!s->addr_ok && !resolve(s)) {
    fail(s, MQTT_ERR_DNS, 0);
    return;
  }
  s->fd = socket(AF_INET, SOCK_STREAM, IPPROTO_TCP);
  if (s->fd < 0) {
    fail(s, MQTT_ERR_SOCKET, 0);
    return;
  }
  fcntl(s->fd, F_SETFL, fcntl(s->fd, F_GETFL, 0) | O_NONBLOCK);
  setsockopt(s->fd, IPPROTO_TCP, TCP_NODELAY, &one, sizeof(one));

  if (connect(s->fd, (struct sockaddr *)&s->addr, sizeof(s->addr)) == 0) {
    send_connect(s);
  } else if (errno != EINPROGRESS) {
    fail(s, MQTT_ERR_SOCKET, 0);
  }
}

// Called while ST_CONNECTING: has the non-blocking connect finished?
static void check_connect(mqtt_session_t *s) {
  int err = 0;
  socklen_t len = sizeof(err);
  struct sockaddr_in peer;
  socklen_t plen = sizeof(peer);

  if (getsockopt(s->fd, SOL_SOCKET, SO_ERROR, &err, &len) != 0 || err != 0) {
    fail(s, MQTT_ERR_SOCKET, 0);
  } else if (getpeername(s->fd, (struct sockaddr *)&peer, &plen) == 0) {
    send_connect(s);
  }
  // else still in progress
}

// ---------------------------------------------------------------------------
// Receive

// Handle one complete (or, for an oversize PUBLISH, truncated) packet.
// Returns false if the connection was dropped.
static bool process(mqtt_session_t *s, const uint8_t *buf, size_t avail, size_t total) {
  mqtt_packet_t p;
  mqtt_event_t ev;
  inflight_t *f;

  if (!mqtt_decode(buf, avail, total, &p)) {
    MQTT_LOG("bad packet type %u, %u bytes", (unsigned)(buf[0] >> 4), (unsigned)total);
    fail(s, MQTT_ERR_PROTOCOL, 0);
    return false;
  }
  memset(&ev, 0, sizeof(ev));

  if (s->st == ST_WAIT_CONNACK) {
    if (p.type != MQTT_CONNACK) {
      fail(s, MQTT_ERR_PROTOCOL, 0);
      return false;
    }
    if (p.return_code != MQTT_CONNACK_ACCEPTED) {
      fail(s, MQTT_ERR_REFUSED, p.return_code);
      return false;
    }
    s->st = ST_UP;
    s->backoff_ms = MQTT_BACKOFF_MIN_MS;
    MQTT_LOG("connected, session present %d", p.session_present);
    ev.type = MQTT_EV_CONNECTED;
    ev.session_present = p.session_present;
    emit(s, &ev);
    return true;
  }

  switch (p.type) {
    case MQTT_PUBLISH:
      ev.type = MQTT_EV_MESSAGE;
      ev.topic = p.topic;
      ev.topic_len = p.topic_len;
      ev.payload = p.payload;
      ev.payload_len = p.payload_len;
      ev.truncated = p.payload_len < p.payload_total;
      ev.qos = p.qos;
      ev.retain = p.retain;
      ev.dup = p.dup;
      ev.pid = p.pid;
      if (ev.truncated) {
        MQTT_LOG("message on %.*s truncated from %u to %u bytes", (int)p.topic_len, p.topic,
                 (unsigned)p.payload_total, (unsigned)p.payload_len);
      }
      emit(s, &ev);
      if (p.qos == 1 && s->cfg.auto_puback && !queue_ack(s, p.pid)) {
        fail(s, MQTT_ERR_BUSY, 0);  // tx has been stalled for 32 messages
        return false;
      }
      return true;

    case MQTT_PUBACK:
    case MQTT_SUBACK:
    case MQTT_UNSUBACK: {
      uint8_t req = p.type == MQTT_PUBACK ? MQTT_PUBLISH
                  : p.type == MQTT_SUBACK ? MQTT_SUBSCRIBE : MQTT_UNSUBSCRIBE;
      f = find_inflight(s, req, p.pid);
      if (!f) return true;  // late ack for something already completed
      ev.type = p.type == MQTT_PUBACK ? MQTT_EV_PUBACK
              : p.type == MQTT_SUBACK ? MQTT_EV_SUBACK : MQTT_EV_UNSUBACK;
      ev.pid = p.pid;
      ev.ref = f->ref;
      ev.granted_qos = p.granted_qos;
      free_inflight(f);  // before the callback, so it can reuse the slot
      emit(s, &ev);
      return true;
    }

    case MQTT_PINGRESP:
      s->ping_out = false;
      return true;

    default:
      fail(s, MQTT_ERR_PROTOCOL, 0);
      return false;
  }
}

static void do_read(mqtt_session_t *s) {
  uint8_t scratch[128];
  size_t cap = s->cfg.rx_cap;

  for (int i = 0; i < MAX_RECV_PER_POLL; i++) {
    ssize_t n;

    if (s->rx_skip) {
      n = recv(s->fd, scratch, s->rx_skip < sizeof(scratch) ? s->rx_skip : sizeof(scratch), 0);
    } else {
      n = recv(s->fd, s->rx + s->rx_len, cap - s->rx_len, 0);
    }
    if (n == 0) {
      fail(s, MQTT_ERR_SOCKET, 0);  // broker closed the connection
      return;
    }
    if (n < 0) {
      if (errno == EAGAIN || errno == EWOULDBLOCK) return;
      fail(s, MQTT_ERR_SOCKET, 0);
      return;
    }

    if (s->rx_skip) {
      s->rx_skip -= (size_t)n;
      if (s->rx_skip == 0) {
        if (!process(s, s->rx, s->rx_len, s->rx_total)) return;
        s->rx_len = s->rx_total = 0;
      }
      continue;
    }

    s->rx_len += (size_t)n;
    while (s->rx_len) {
      size_t hdr;
      uint32_t rem;
      int r = mqtt_parse_header(s->rx, s->rx_len, &hdr, &rem);
      if (r < 0) {
        fail(s, MQTT_ERR_PROTOCOL, 0);
        return;
      }
      if (r == 0) break;
      size_t total = hdr + rem;
      if (total <= s->rx_len) {
        if (!process(s, s->rx, total, total)) return;
        memmove(s->rx, s->rx + total, s->rx_len - total);
        s->rx_len -= total;
      } else {
        // Incomplete. An oversize packet starts at rx[0]: fill the buffer, then
        // discard the rest.
        if (total > cap && s->rx_len == cap) {
          s->rx_total = total;
          s->rx_skip = total - cap;
        }
        break;
      }
    }
  }
}

// ---------------------------------------------------------------------------
// Transmit

// Move pending PUBACKs and unsent in-flight requests into the tx buffer
static void pump(mqtt_session_t *s) {
  uint8_t ack[4];

  while (s->ack_count) {
    mqtt_enc_puback(ack, sizeof(ack), s->acks[s->ack_head]);
    if (!tx_append(s, ack, 4)) return;
    s->ack_head = (s->ack_head + 1) % ACK_QUEUE;
    s->ack_count--;
  }
  for (;;) {
    inflight_t *next = NULL;
    for (unsigned i = 0; i < s->cfg.max_inflight; i++) {
      inflight_t *f = &s->inflight[i];
      if (f->pkt && !f->sent && (!next || (int32_t)(f->seq - next->seq) < 0)) next = f;
    }
    if (!next) return;
    if (next->type == MQTT_PUBLISH && next->ever_sent) mqtt_set_dup(next->pkt);
    if (!tx_append(s, next->pkt, next->len)) return;
    next->sent = next->ever_sent = true;
  }
}

static void flush(mqtt_session_t *s) {
  while (s->tx_len) {
    ssize_t n = send(s->fd, s->tx, s->tx_len, MSG_DONTWAIT | MSG_NOSIGNAL);
    if (n < 0) {
      if (errno == EAGAIN || errno == EWOULDBLOCK) return;
      fail(s, MQTT_ERR_SOCKET, 0);
      return;
    }
    memmove(s->tx, s->tx + n, s->tx_len - (size_t)n);
    s->tx_len -= (size_t)n;
    s->last_tx_progress = s->now;
  }
}

// ---------------------------------------------------------------------------
// Public API

mqtt_session_t *mqtt_session_new(const mqtt_cfg_t *cfg, mqtt_event_cb_t cb, void *user) {
  bool ok = true;

  if (!cfg->host || !cfg->client_id || cfg->will_qos > 1) return NULL;
  mqtt_session_t *s = (mqtt_session_t *)calloc(1, sizeof(*s));
  if (!s) return NULL;

  s->cfg = *cfg;
  if (!s->cfg.port) s->cfg.port = 1883;
  if (!s->cfg.keepalive_s) s->cfg.keepalive_s = DEFAULT_KEEPALIVE_S;
  if (!s->cfg.rx_cap) s->cfg.rx_cap = DEFAULT_BUF;
  if (!s->cfg.tx_cap) s->cfg.tx_cap = DEFAULT_BUF;
  if (s->cfg.rx_cap < MIN_BUF) s->cfg.rx_cap = MIN_BUF;
  if (s->cfg.tx_cap < MIN_BUF) s->cfg.tx_cap = MIN_BUF;
  if (!s->cfg.max_inflight) s->cfg.max_inflight = DEFAULT_INFLIGHT;

  s->cfg.host = s->host = dup_str(cfg->host, &ok);
  s->cfg.client_id = s->client_id = dup_str(cfg->client_id, &ok);
  s->cfg.username = s->username = dup_str(cfg->username, &ok);
  s->cfg.password = s->password = dup_str(cfg->password, &ok);
  s->cfg.will_topic = s->will_topic = dup_str(cfg->will_topic, &ok);
  if (cfg->will_topic && cfg->will_len) {
    s->will_payload = (uint8_t *)malloc(cfg->will_len);
    if (s->will_payload) {
      memcpy(s->will_payload, cfg->will_payload, cfg->will_len);
    } else {
      ok = false;
    }
  }
  s->cfg.will_payload = s->will_payload;
  if (!cfg->will_topic) s->cfg.will_len = 0;

  s->rx = (uint8_t *)malloc(s->cfg.rx_cap);
  s->tx = (uint8_t *)malloc(s->cfg.tx_cap);
  s->inflight = (inflight_t *)calloc(s->cfg.max_inflight, sizeof(inflight_t));
  if (!ok || !s->rx || !s->tx || !s->inflight) {
    mqtt_session_free(s);
    return NULL;
  }

  s->cb = cb;
  s->user = user;
  s->fd = -1;
  s->st = ST_IDLE;
  s->backoff_ms = MQTT_BACKOFF_MIN_MS;
  return s;
}

void mqtt_session_free(mqtt_session_t *s) {
  if (!s) return;
  close_socket(s);
  if (s->inflight) {
    for (unsigned i = 0; i < s->cfg.max_inflight; i++) free(s->inflight[i].pkt);
  }
  free(s->inflight);
  free(s->rx);
  free(s->tx);
  free(s->host);
  free(s->client_id);
  free(s->username);
  free(s->password);
  free(s->will_topic);
  free(s->will_payload);
  free(s);
}

void mqtt_session_poll(mqtt_session_t *s, uint32_t now_ms, bool readable, bool writable) {
  s->now = now_ms;

  switch (s->st) {
    case ST_STOPPED:
      return;
    case ST_IDLE:
      start_connect(s);
      return;
    case ST_BACKOFF:
      if (after(now_ms, s->deadline)) start_connect(s);
      return;
    case ST_CONNECTING:
      if (after(now_ms, s->deadline)) {
        fail(s, MQTT_ERR_TIMEOUT, 0);
      } else if (writable) {
        check_connect(s);
      }
      if (s->st != ST_WAIT_CONNACK) return;
      break;  // connected: flush the CONNECT now
    case ST_WAIT_CONNACK:
    case ST_UP:
      break;
  }

  if (readable) {
    do_read(s);
    if (s->fd < 0) return;
  }

  if (s->st == ST_WAIT_CONNACK) {
    if (after(now_ms, s->deadline)) {
      fail(s, MQTT_ERR_TIMEOUT, 0);
      return;
    }
  } else {  // ST_UP
    if (s->ping_out && after(now_ms, s->ping_sent + MQTT_PING_TIMEOUT_MS)) {
      fail(s, MQTT_ERR_TIMEOUT, 0);
      return;
    }
    if (!s->ping_out && after(now_ms, s->last_tx + s->cfg.keepalive_s * 1000u)) {
      uint8_t ping[2];
      mqtt_enc_pingreq(ping, sizeof(ping));
      if (tx_append(s, ping, sizeof(ping))) {
        s->ping_out = true;
        s->ping_sent = now_ms;
      }
    }
    pump(s);
  }

  if (s->tx_len) {
    flush(s);
    if (s->fd < 0) return;
    if (s->tx_len && after(now_ms, s->last_tx_progress + MQTT_PING_TIMEOUT_MS)) {
      fail(s, MQTT_ERR_TIMEOUT, 0);  // the socket has not accepted data for 10 s
    }
  }
}

int mqtt_session_fd(const mqtt_session_t *s) {
  return s->fd;
}

bool mqtt_session_want_write(const mqtt_session_t *s) {
  if (s->fd < 0) return false;
  if (s->st == ST_CONNECTING || s->tx_len) return true;
  if (s->st != ST_UP) return false;
  if (s->ack_count) return true;
  for (unsigned i = 0; i < s->cfg.max_inflight; i++) {
    if (s->inflight[i].pkt && !s->inflight[i].sent) return true;
  }
  return false;
}

bool mqtt_session_connected(const mqtt_session_t *s) {
  return s->st == ST_UP;
}

// Add a QoS 1 request to the in-flight table. enc() fills pkt and returns its length.
static mqtt_err_t add_inflight(mqtt_session_t *s, uint8_t type, size_t size, uint32_t ref,
                               uint16_t *pid_out, const char *str, const uint8_t *payload,
                               size_t len, uint8_t qos, bool retain) {
  inflight_t *f = NULL;
  size_t n = 0;

  for (unsigned i = 0; i < s->cfg.max_inflight && !f; i++) {
    if (!s->inflight[i].pkt) f = &s->inflight[i];
  }
  if (!f) return MQTT_ERR_BUSY;

  uint8_t *pkt = (uint8_t *)malloc(size);
  if (!pkt) return MQTT_ERR_NO_MEM;
  uint16_t pid = alloc_pid(s);

  switch (type) {
    case MQTT_PUBLISH:
      n = mqtt_enc_publish(pkt, size, str, payload, len, qos, retain, false, pid);
      break;
    case MQTT_SUBSCRIBE:
      n = mqtt_enc_subscribe(pkt, size, pid, str, qos);
      break;
    case MQTT_UNSUBSCRIBE:
      n = mqtt_enc_unsubscribe(pkt, size, pid, str);
      break;
  }
  if (n == 0) {
    free(pkt);
    return MQTT_ERR_ARG;
  }

  f->pkt = pkt;
  f->len = (uint16_t)n;
  f->pid = pid;
  f->type = type;
  f->ref = ref;
  f->seq = ++s->seq;
  f->sent = f->ever_sent = false;
  if (pid_out) *pid_out = pid;
  return MQTT_OK;
}

mqtt_err_t mqtt_session_publish(mqtt_session_t *s, const char *topic, const uint8_t *payload,
                                size_t len, uint8_t qos, bool retain, uint32_t ref, uint16_t *pid) {
  if (s->st == ST_STOPPED) return MQTT_ERR_STOPPED;
  if (!topic || qos > 1) return MQTT_ERR_ARG;
  size_t size = mqtt_publish_size(strlen(topic), len, qos);
  if (size == 0 || size > s->cfg.tx_cap) return MQTT_ERR_TOO_BIG;
  if (pid) *pid = 0;

  if (qos == 1) return add_inflight(s, MQTT_PUBLISH, size, ref, pid, topic, payload, len, 1, retain);

  if (s->st != ST_UP) return MQTT_ERR_NOT_CONNECTED;
  if (s->tx_len + size > s->cfg.tx_cap) return MQTT_ERR_BUSY;
  size_t n = mqtt_enc_publish(s->tx + s->tx_len, size, topic, payload, len, 0, retain, false, 0);
  if (n == 0) return MQTT_ERR_ARG;
  s->tx_len += n;
  s->last_tx = s->now;
  return MQTT_OK;
}

mqtt_err_t mqtt_session_subscribe(mqtt_session_t *s, const char *filter, uint8_t qos,
                                  uint32_t ref, uint16_t *pid) {
  if (s->st == ST_STOPPED) return MQTT_ERR_STOPPED;
  if (!filter || qos > 1) return MQTT_ERR_ARG;
  size_t size = 5 + 2 + 2 + strlen(filter) + 1;  // header (max) + pid + filter + QoS
  if (size > s->cfg.tx_cap) return MQTT_ERR_TOO_BIG;
  return add_inflight(s, MQTT_SUBSCRIBE, size, ref, pid, filter, NULL, 0, qos, false);
}

mqtt_err_t mqtt_session_unsubscribe(mqtt_session_t *s, const char *filter, uint32_t ref,
                                    uint16_t *pid) {
  if (s->st == ST_STOPPED) return MQTT_ERR_STOPPED;
  if (!filter) return MQTT_ERR_ARG;
  size_t size = 5 + 2 + 2 + strlen(filter);
  if (size > s->cfg.tx_cap) return MQTT_ERR_TOO_BIG;
  return add_inflight(s, MQTT_UNSUBSCRIBE, size, ref, pid, filter, NULL, 0, 0, false);
}

mqtt_err_t mqtt_session_puback(mqtt_session_t *s, uint16_t pid) {
  if (s->st == ST_STOPPED) return MQTT_ERR_STOPPED;
  if (pid == 0) return MQTT_ERR_ARG;
  // A PUBACK belongs to the connection the message arrived on; after a reconnect
  // the broker redelivers instead (clean_session = false).
  if (s->st != ST_UP) return MQTT_ERR_NOT_CONNECTED;
  return queue_ack(s, pid) ? MQTT_OK : MQTT_ERR_BUSY;
}

void mqtt_session_stop(mqtt_session_t *s) {
  if (s->st == ST_UP && s->fd >= 0) {
    uint8_t d[2];
    flush(s);
    if (s->fd >= 0) {
      mqtt_enc_disconnect(d, sizeof(d));
      send(s->fd, d, sizeof(d), MSG_DONTWAIT | MSG_NOSIGNAL);  // best effort
    }
  }
  close_socket(s);
  s->st = ST_STOPPED;
}

const char *mqtt_err_str(mqtt_err_t err) {
  switch (err) {
    case MQTT_OK: return "ok";
    case MQTT_ERR_ARG: return "invalid argument";
    case MQTT_ERR_TOO_BIG: return "packet too big";
    case MQTT_ERR_BUSY: return "busy";
    case MQTT_ERR_NOT_CONNECTED: return "not connected";
    case MQTT_ERR_NO_MEM: return "out of memory";
    case MQTT_ERR_STOPPED: return "stopped";
    case MQTT_ERR_DNS: return "DNS lookup failed";
    case MQTT_ERR_SOCKET: return "socket error or closed";
    case MQTT_ERR_TIMEOUT: return "timeout";
    case MQTT_ERR_REFUSED: return "connection refused";
    case MQTT_ERR_PROTOCOL: return "protocol error";
  }
  return "?";
}
