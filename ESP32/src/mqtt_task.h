/*
 * MQTT task: owns all broker sessions and their sockets.
 *
 * Each session occupies a slot (0..MQTT_MAX_SESSIONS-1) chosen by the caller, e.g.
 * slot 0 for the bridge's own status connection and one slot per radio client.
 * Each slot has a handler, called in the MQTT task for every event on that slot:
 * connect/disconnect, incoming messages, acknowledgements and rejected requests.
 * No other task needs to read events.
 *
 * Handlers run in the MQTT task, which serves every slot, so they must return
 * quickly and must not block (no delay(), no waiting on queues; pass work to another
 * task's queue instead). Event pointers (topic, payload) are valid only during the call.
 *
 * Requests (mqtt_publish etc.):
 *  - From another task: the request is queued for the MQTT task and the call returns
 *    at once. MQTT_OK means queued; the outcome arrives later at the slot's handler
 *    (MQTT_EV_PUBACK / SUBACK / UNSUBACK, or MQTT_EV_REJECTED with ref and err).
 *  - From a handler: the request goes straight to the session, and the return value is
 *    the session's result (e.g. MQTT_ERR_BUSY if the in-flight table is full). No
 *    MQTT_EV_REJECTED is generated for it.
 * mqtt_open() and mqtt_close() are always queued, so a handler may close its own slot.
 */
#pragma once

#include <Arduino.h>
#include <string.h>

#include "mqtt_session.h"

#define MQTT_MAX_SESSIONS 8  // each uses one lwIP socket
#define MQTT_TASK_CORE 1
#define MQTT_TASK_PRIORITY 3
#define MQTT_TASK_STACK 8192
#define MQTT_TICK_MS 10      // longest wait in select(): command latency and timer granularity

// Called in the MQTT task. For MQTT_EV_MESSAGE, ev->topic is NOT NUL-terminated:
// use ev->topic_len, or mqtt_topic_is().
typedef void (*mqtt_handler_t)(uint8_t slot, const mqtt_event_t *ev, void *user);

bool mqtt_task_start();

// Open a session in slot with the given handler. cfg is copied. Returns MQTT_OK if
// queued. If the slot is already in use, the new session is discarded and the existing
// slot's handler gets MQTT_EV_REJECTED (ref 0, MQTT_ERR_ARG).
mqtt_err_t mqtt_open(uint8_t slot, const mqtt_cfg_t *cfg, mqtt_handler_t handler, void *user);

// Send DISCONNECT and free the slot. No further events are delivered for it.
mqtt_err_t mqtt_close(uint8_t slot);

// Returns MQTT_OK (queued, or done if called from a handler) or an error:
// MQTT_ERR_BUSY if the command queue is full, MQTT_ERR_NO_MEM, MQTT_ERR_ARG for a bad
// slot or NULL topic, or from a handler any mqtt_session_* result.
mqtt_err_t mqtt_publish(uint8_t slot, const char *topic, const void *payload, size_t len,
                        uint8_t qos, bool retain, uint32_t ref);
mqtt_err_t mqtt_subscribe(uint8_t slot, const char *filter, uint8_t qos, uint32_t ref);
mqtt_err_t mqtt_unsubscribe(uint8_t slot, const char *filter, uint32_t ref);
mqtt_err_t mqtt_puback(uint8_t slot, uint16_t pid);  // sessions with auto_puback = false

// Compare an MQTT_EV_MESSAGE topic with a NUL-terminated string
static inline bool mqtt_topic_is(const mqtt_event_t *ev, const char *topic) {
  size_t n = strlen(topic);
  return ev->topic_len == n && memcmp(ev->topic, topic, n) == 0;
}
