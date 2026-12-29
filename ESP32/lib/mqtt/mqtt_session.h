/*
 * Non-blocking MQTT 3.1.1 client session (one broker connection).
 *
 * Single-threaded and poll-driven: the owner calls mqtt_session_poll() regularly
 * (from one task only) and the session never blocks except in getaddrinfo() for a
 * host name; use an IP address for the broker to avoid that. Uses BSD sockets
 * (lwIP on the ESP32, POSIX on a desktop host).
 *
 * Behaviour:
 *  - Connects, and reconnects after any failure with a back-off of 1 s doubling to
 *    60 s, until mqtt_session_stop() is called.
 *  - QoS 1 PUBLISH, SUBSCRIBE and UNSUBSCRIBE are held in an in-flight table until
 *    acknowledged. They may be queued while disconnected, and everything still in
 *    flight is re-sent after each reconnect (PUBLISH with DUP set).
 *  - Incoming QoS 1 PUBLISH is acknowledged automatically if cfg.auto_puback is set,
 *    otherwise the owner must call mqtt_session_puback() with the event's pid.
 *  - Keep-alive: PINGREQ when nothing has been sent for keepalive_s; the connection
 *    is dropped if no PINGRESP arrives within MQTT_PING_TIMEOUT_MS.
 */
#ifndef MQTT_SESSION_H
#define MQTT_SESSION_H

#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>

#ifdef __cplusplus
extern "C" {
#endif

#define MQTT_CONNECT_TIMEOUT_MS 10000  // TCP connect + CONNACK
#define MQTT_PING_TIMEOUT_MS 10000
#define MQTT_BACKOFF_MIN_MS 1000
#define MQTT_BACKOFF_MAX_MS 60000

typedef enum {
  MQTT_OK = 0,
  MQTT_ERR_ARG,            // invalid topic/filter/QoS
  MQTT_ERR_TOO_BIG,        // packet larger than tx_cap
  MQTT_ERR_BUSY,           // in-flight table or tx buffer full; retry later
  MQTT_ERR_NOT_CONNECTED,  // QoS 0 publish while not connected
  MQTT_ERR_NO_MEM,
  MQTT_ERR_STOPPED,        // session stopped
  // Disconnect reasons
  MQTT_ERR_DNS,
  MQTT_ERR_SOCKET,         // socket/connect/send/recv error or connection closed
  MQTT_ERR_TIMEOUT,        // connect, CONNACK or PINGRESP timeout
  MQTT_ERR_REFUSED,        // CONNACK return code != 0 (see event.connack_code)
  MQTT_ERR_PROTOCOL,       // malformed or unexpected packet from the broker
} mqtt_err_t;

typedef struct {
  const char *host;            // broker IP address (preferred) or host name
  uint16_t port;               // 1883
  const char *client_id;
  const char *username;        // NULL = none
  const char *password;        // NULL = none
  const char *will_topic;      // NULL = no will
  const uint8_t *will_payload;
  uint16_t will_len;
  uint8_t will_qos;
  bool will_retain;
  uint16_t keepalive_s;        // 0 = default (60)
  bool clean_session;
  bool auto_puback;            // acknowledge incoming QoS 1 PUBLISH on receipt
  uint16_t rx_cap;             // receive buffer; 0 = default (1024)
  uint16_t tx_cap;             // transmit buffer and max packet size; 0 = default (1024)
  uint8_t max_inflight;        // 0 = default (8)
} mqtt_cfg_t;

typedef enum {
  MQTT_EV_CONNECTED,           // session_present
  MQTT_EV_DISCONNECTED,        // err, connack_code (if MQTT_ERR_REFUSED)
  MQTT_EV_MESSAGE,             // topic, payload, qos, retain, dup, pid (QoS 1)
  MQTT_EV_PUBACK,              // pid, ref
  MQTT_EV_SUBACK,              // pid, ref, granted_qos (0x80 = refused)
  MQTT_EV_UNSUBACK,            // pid, ref
  MQTT_EV_REJECTED,            // ref, err: a request queued through mqtt_task was refused
} mqtt_ev_type_t;

typedef struct {
  mqtt_ev_type_t type;
  mqtt_err_t err;
  uint32_t ref;                // caller's tag from publish/subscribe/unsubscribe
  uint16_t pid;
  bool session_present;
  uint8_t connack_code;
  uint8_t granted_qos;
  // MQTT_EV_MESSAGE. Pointers are valid only during the callback.
  const char *topic;           // not NUL-terminated
  uint16_t topic_len;
  const uint8_t *payload;
  size_t payload_len;          // bytes available
  bool truncated;              // payload was larger than rx_cap allowed; tail dropped
  uint8_t qos;
  bool retain, dup;
} mqtt_event_t;

typedef struct mqtt_session mqtt_session_t;

// Event callback, called from mqtt_session_poll(). It may call publish, subscribe,
// unsubscribe and puback on the same session, but not stop or free.
typedef void (*mqtt_event_cb_t)(mqtt_session_t *s, const mqtt_event_t *ev, void *user);

// Create a session. All strings and the will payload are copied. No I/O is done
// until the first mqtt_session_poll(). Returns NULL on bad config or no memory.
mqtt_session_t *mqtt_session_new(const mqtt_cfg_t *cfg, mqtt_event_cb_t cb, void *user);

// Close the socket and free everything. In-flight requests are dropped silently.
void mqtt_session_free(mqtt_session_t *s);

// Drive the session: timers, connect progress, receive and transmit. readable and
// writable say whether select() reported the socket ready; passing true when it is
// not is harmless (non-blocking calls just return EAGAIN).
void mqtt_session_poll(mqtt_session_t *s, uint32_t now_ms, bool readable, bool writable);

// Socket to watch for reading, or -1. If mqtt_session_want_write() is true, also
// watch it for writing.
int mqtt_session_fd(const mqtt_session_t *s);
bool mqtt_session_want_write(const mqtt_session_t *s);

bool mqtt_session_connected(const mqtt_session_t *s);

// Requests. On MQTT_OK, a QoS 1 publish, subscribe or unsubscribe is in flight and
// completes with MQTT_EV_PUBACK / SUBACK / UNSUBACK carrying ref. *pid (may be NULL)
// receives the packet ID (0 for QoS 0).
mqtt_err_t mqtt_session_publish(mqtt_session_t *s, const char *topic, const uint8_t *payload,
                                size_t len, uint8_t qos, bool retain, uint32_t ref, uint16_t *pid);
mqtt_err_t mqtt_session_subscribe(mqtt_session_t *s, const char *filter, uint8_t qos,
                                  uint32_t ref, uint16_t *pid);
mqtt_err_t mqtt_session_unsubscribe(mqtt_session_t *s, const char *filter, uint32_t ref,
                                    uint16_t *pid);
mqtt_err_t mqtt_session_puback(mqtt_session_t *s, uint16_t pid);

// Send DISCONNECT (if connected), close the socket and stop reconnecting.
// The broker discards the will after a DISCONNECT.
void mqtt_session_stop(mqtt_session_t *s);

const char *mqtt_err_str(mqtt_err_t err);

#ifdef __cplusplus
}
#endif

#endif
