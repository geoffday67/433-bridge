/*
 * MQTT task. See mqtt_task.h.
 */
#include "mqtt_task.h"

#include <freertos/queue.h>
#include <lwip/sockets.h>

typedef enum { CMD_OPEN, CMD_CLOSE, CMD_PUBLISH, CMD_SUBSCRIBE, CMD_UNSUBSCRIBE, CMD_PUBACK } op_t;

typedef struct {
  op_t op;
  uint8_t slot;
  uint8_t qos;
  bool retain;
  uint16_t pid;
  uint32_t ref;
  mqtt_session_t *sess;    // CMD_OPEN: created by the caller, owned by the task from then on
  mqtt_handler_t handler;  // CMD_OPEN
  void *user;              // CMD_OPEN
  char *topic;             // points after the struct
  uint8_t *payload;
  size_t len;
} cmd_t;

typedef struct {
  mqtt_session_t *s;       // NULL = free
  mqtt_handler_t handler;
  void *user;
} slot_t;

#define CMD_QUEUE_LEN 32

static QueueHandle_t cmd_q;
static TaskHandle_t task_handle;
static slot_t slots[MQTT_MAX_SESSIONS];  // only accessed by the MQTT task

static bool in_task() {
  return task_handle != NULL && xTaskGetCurrentTaskHandle() == task_handle;
}

// ---------------------------------------------------------------------------
// Events (in the MQTT task)

static void session_cb(mqtt_session_t *s, const mqtt_event_t *ev, void *user) {
  uint8_t i = (uint8_t)(uintptr_t)user;
  if (slots[i].s == s && slots[i].handler) slots[i].handler(i, ev, slots[i].user);
}

static void reject(uint8_t slot, uint32_t ref, mqtt_err_t err) {
  if (!slots[slot].handler) {
    printf("[mqtt] slot %u: request ref %lu dropped (%s), slot not open\n", slot,
           (unsigned long)ref, mqtt_err_str(err));
    return;
  }
  mqtt_event_t ev;
  memset(&ev, 0, sizeof(ev));
  ev.type = MQTT_EV_REJECTED;
  ev.ref = ref;
  ev.err = err;
  slots[slot].handler(slot, &ev, slots[slot].user);
}

// ---------------------------------------------------------------------------
// Task

static void handle(cmd_t *c) {
  slot_t *sl = &slots[c->slot];
  mqtt_err_t err = MQTT_OK;

  switch (c->op) {
    case CMD_OPEN:
      if (sl->s) {
        mqtt_session_free(c->sess);
        err = MQTT_ERR_ARG;  // slot in use
      } else {
        sl->s = c->sess;
        sl->handler = c->handler;
        sl->user = c->user;
      }
      break;
    case CMD_CLOSE:
      if (sl->s) {
        mqtt_session_t *s = sl->s;
        memset(sl, 0, sizeof(*sl));  // first, so stopping delivers no events
        mqtt_session_stop(s);
        mqtt_session_free(s);
      }
      return;
    case CMD_PUBLISH:
      err = sl->s ? mqtt_session_publish(sl->s, c->topic, c->payload, c->len, c->qos, c->retain,
                                         c->ref, NULL)
                  : MQTT_ERR_STOPPED;
      break;
    case CMD_SUBSCRIBE:
      err = sl->s ? mqtt_session_subscribe(sl->s, c->topic, c->qos, c->ref, NULL) : MQTT_ERR_STOPPED;
      break;
    case CMD_UNSUBSCRIBE:
      err = sl->s ? mqtt_session_unsubscribe(sl->s, c->topic, c->ref, NULL) : MQTT_ERR_STOPPED;
      break;
    case CMD_PUBACK:
      err = sl->s ? mqtt_session_puback(sl->s, c->pid) : MQTT_ERR_STOPPED;
      break;
  }
  if (err != MQTT_OK) reject(c->slot, c->ref, err);
}

static void mqtt_task(void *arg) {
  (void)arg;
  for (;;) {
    cmd_t *c;
    while (xQueueReceive(cmd_q, &c, 0) == pdTRUE) {
      handle(c);
      free(c);
    }

    fd_set rd, wr;
    int fds[MQTT_MAX_SESSIONS];
    int maxfd = -1;
    FD_ZERO(&rd);
    FD_ZERO(&wr);
    for (int i = 0; i < MQTT_MAX_SESSIONS; i++) {
      fds[i] = slots[i].s ? mqtt_session_fd(slots[i].s) : -1;
      if (fds[i] < 0) continue;
      FD_SET(fds[i], &rd);
      if (mqtt_session_want_write(slots[i].s)) FD_SET(fds[i], &wr);
      if (fds[i] > maxfd) maxfd = fds[i];
    }

    if (maxfd >= 0) {
      struct timeval tv = {0, MQTT_TICK_MS * 1000};
      if (select(maxfd + 1, &rd, &wr, NULL, &tv) < 0) {
        FD_ZERO(&rd);
        FD_ZERO(&wr);
        vTaskDelay(1);
      }
    } else {
      vTaskDelay(pdMS_TO_TICKS(MQTT_TICK_MS));
    }

    uint32_t now = millis();
    for (int i = 0; i < MQTT_MAX_SESSIONS; i++) {
      if (!slots[i].s) continue;
      bool r = fds[i] >= 0 && FD_ISSET(fds[i], &rd);
      bool w = fds[i] >= 0 && FD_ISSET(fds[i], &wr);
      mqtt_session_poll(slots[i].s, now, r, w);
    }
  }
}

bool mqtt_task_start() {
  if (cmd_q) return true;
  cmd_q = xQueueCreate(CMD_QUEUE_LEN, sizeof(cmd_t *));
  if (!cmd_q) return false;
  return xTaskCreatePinnedToCore(mqtt_task, "mqtt", MQTT_TASK_STACK, NULL, MQTT_TASK_PRIORITY,
                                 &task_handle, MQTT_TASK_CORE) == pdPASS;
}

// ---------------------------------------------------------------------------
// Requests (any task)

static cmd_t *new_cmd(op_t op, uint8_t slot, const char *topic, const void *payload, size_t len) {
  size_t tlen = topic ? strlen(topic) + 1 : 0;
  cmd_t *c = (cmd_t *)calloc(1, sizeof(cmd_t) + tlen + len);
  if (!c) return NULL;
  c->op = op;
  c->slot = slot;
  if (topic) {
    c->topic = (char *)(c + 1);
    memcpy(c->topic, topic, tlen);
  }
  if (len) {
    c->payload = (uint8_t *)(c + 1) + tlen;
    memcpy(c->payload, payload, len);
  }
  c->len = len;
  return c;
}

// Queue a command without waiting (the MQTT task may be the caller)
static mqtt_err_t send_cmd(cmd_t *c) {
  if (!c) return MQTT_ERR_NO_MEM;
  if (!cmd_q) {
    if (c->op == CMD_OPEN) mqtt_session_free(c->sess);
    free(c);
    return MQTT_ERR_STOPPED;  // mqtt_task_start() not called
  }
  if (xQueueSend(cmd_q, &c, 0) != pdTRUE) {
    if (c->op == CMD_OPEN) mqtt_session_free(c->sess);
    free(c);
    return MQTT_ERR_BUSY;
  }
  return MQTT_OK;
}

static bool slot_ok(uint8_t slot) {
  return slot < MQTT_MAX_SESSIONS;
}

mqtt_err_t mqtt_open(uint8_t slot, const mqtt_cfg_t *cfg, mqtt_handler_t handler, void *user) {
  if (!slot_ok(slot) || !cfg) return MQTT_ERR_ARG;
  cmd_t *c = new_cmd(CMD_OPEN, slot, NULL, NULL, 0);
  if (!c) return MQTT_ERR_NO_MEM;
  c->sess = mqtt_session_new(cfg, session_cb, (void *)(uintptr_t)slot);
  if (!c->sess) {
    free(c);
    return MQTT_ERR_ARG;  // bad config or no memory
  }
  c->handler = handler;
  c->user = user;
  return send_cmd(c);
}

mqtt_err_t mqtt_close(uint8_t slot) {
  if (!slot_ok(slot)) return MQTT_ERR_ARG;
  return send_cmd(new_cmd(CMD_CLOSE, slot, NULL, NULL, 0));
}

mqtt_err_t mqtt_publish(uint8_t slot, const char *topic, const void *payload, size_t len,
                        uint8_t qos, bool retain, uint32_t ref) {
  if (!slot_ok(slot) || !topic || (len && !payload)) return MQTT_ERR_ARG;
  if (in_task()) {
    mqtt_session_t *s = slots[slot].s;
    return s ? mqtt_session_publish(s, topic, (const uint8_t *)payload, len, qos, retain, ref, NULL)
             : MQTT_ERR_STOPPED;
  }
  cmd_t *c = new_cmd(CMD_PUBLISH, slot, topic, payload, len);
  if (!c) return MQTT_ERR_NO_MEM;
  c->qos = qos;
  c->retain = retain;
  c->ref = ref;
  return send_cmd(c);
}

mqtt_err_t mqtt_subscribe(uint8_t slot, const char *filter, uint8_t qos, uint32_t ref) {
  if (!slot_ok(slot) || !filter) return MQTT_ERR_ARG;
  if (in_task()) {
    mqtt_session_t *s = slots[slot].s;
    return s ? mqtt_session_subscribe(s, filter, qos, ref, NULL) : MQTT_ERR_STOPPED;
  }
  cmd_t *c = new_cmd(CMD_SUBSCRIBE, slot, filter, NULL, 0);
  if (!c) return MQTT_ERR_NO_MEM;
  c->qos = qos;
  c->ref = ref;
  return send_cmd(c);
}

mqtt_err_t mqtt_unsubscribe(uint8_t slot, const char *filter, uint32_t ref) {
  if (!slot_ok(slot) || !filter) return MQTT_ERR_ARG;
  if (in_task()) {
    mqtt_session_t *s = slots[slot].s;
    return s ? mqtt_session_unsubscribe(s, filter, ref, NULL) : MQTT_ERR_STOPPED;
  }
  cmd_t *c = new_cmd(CMD_UNSUBSCRIBE, slot, filter, NULL, 0);
  if (!c) return MQTT_ERR_NO_MEM;
  c->ref = ref;
  return send_cmd(c);
}

mqtt_err_t mqtt_puback(uint8_t slot, uint16_t pid) {
  if (!slot_ok(slot)) return MQTT_ERR_ARG;
  if (in_task()) {
    mqtt_session_t *s = slots[slot].s;
    return s ? mqtt_session_puback(s, pid) : MQTT_ERR_STOPPED;
  }
  cmd_t *c = new_cmd(CMD_PUBACK, slot, NULL, NULL, 0);
  if (!c) return MQTT_ERR_NO_MEM;
  c->pid = pid;
  return send_cmd(c);
}
