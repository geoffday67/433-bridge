/*
 * MQTT 3.1.1 packet encoder/decoder (subset used by the bridge).
 *
 * Pure C, no I/O and no allocation: encoders write into a caller-supplied buffer,
 * decoders return pointers into the caller's buffer. Builds on the ESP32 and on a
 * desktop host (unit tests: pio test -e native).
 *
 * Supported: CONNECT, CONNACK, PUBLISH (QoS 0/1), PUBACK, SUBSCRIBE, SUBACK,
 * UNSUBSCRIBE, UNSUBACK, PINGREQ, PINGRESP, DISCONNECT. No QoS 2.
 */
#ifndef MQTT_CODEC_H
#define MQTT_CODEC_H

#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>

#ifdef __cplusplus
extern "C" {
#endif

// Control packet types (fixed header bits 7..4)
typedef enum {
  MQTT_CONNECT = 1,
  MQTT_CONNACK = 2,
  MQTT_PUBLISH = 3,
  MQTT_PUBACK = 4,
  MQTT_PUBREC = 5,
  MQTT_PUBREL = 6,
  MQTT_PUBCOMP = 7,
  MQTT_SUBSCRIBE = 8,
  MQTT_SUBACK = 9,
  MQTT_UNSUBSCRIBE = 10,
  MQTT_UNSUBACK = 11,
  MQTT_PINGREQ = 12,
  MQTT_PINGRESP = 13,
  MQTT_DISCONNECT = 14,
} mqtt_type_t;

#define MQTT_MAX_REMAINING_LEN 268435455u  // 4-byte varint limit
#define MQTT_SUBACK_FAILURE 0x80

// CONNACK return codes (3.1.1 table 3.1)
#define MQTT_CONNACK_ACCEPTED 0
#define MQTT_CONNACK_BAD_PROTOCOL 1
#define MQTT_CONNACK_ID_REJECTED 2
#define MQTT_CONNACK_UNAVAILABLE 3
#define MQTT_CONNACK_BAD_CREDENTIALS 4
#define MQTT_CONNACK_NOT_AUTHORISED 5

typedef struct {
  const char *client_id;       // required, NUL-terminated
  const char *username;        // NULL = none
  const char *password;        // NULL = none (empty username is sent if no username)
  const char *will_topic;      // NULL = no will
  const uint8_t *will_payload;
  uint16_t will_len;
  uint8_t will_qos;            // 0 or 1
  bool will_retain;
  uint16_t keepalive_s;
  bool clean_session;
} mqtt_connect_t;

// Encoders. Each returns the number of bytes written, or 0 if the packet does not
// fit in cap or an argument is invalid.
size_t mqtt_enc_connect(uint8_t *buf, size_t cap, const mqtt_connect_t *c);
size_t mqtt_enc_publish(uint8_t *buf, size_t cap, const char *topic, const uint8_t *payload,
                        size_t len, uint8_t qos, bool retain, bool dup, uint16_t pid);
size_t mqtt_enc_puback(uint8_t *buf, size_t cap, uint16_t pid);
size_t mqtt_enc_subscribe(uint8_t *buf, size_t cap, uint16_t pid, const char *filter, uint8_t qos);
size_t mqtt_enc_unsubscribe(uint8_t *buf, size_t cap, uint16_t pid, const char *filter);
size_t mqtt_enc_pingreq(uint8_t *buf, size_t cap);
size_t mqtt_enc_disconnect(uint8_t *buf, size_t cap);

// Size a PUBLISH would need (for capacity checks before encoding).
size_t mqtt_publish_size(size_t topic_len, size_t payload_len, uint8_t qos);

// Set the DUP flag in an encoded PUBLISH (byte 0) for redelivery.
static inline void mqtt_set_dup(uint8_t *pkt) { pkt[0] |= 0x08; }

// Parse the fixed header. Returns 1 when complete (*hdr_len = 2..5 bytes,
// *rem_len = remaining length), 0 if more bytes are needed, -1 if malformed.
int mqtt_parse_header(const uint8_t *buf, size_t len, size_t *hdr_len, uint32_t *rem_len);

// Decoded packet. Pointers point into the buffer passed to mqtt_decode().
typedef struct {
  mqtt_type_t type;
  uint8_t flags;               // fixed header bits 3..0
  uint16_t pid;                // PUBLISH (QoS>0), PUBACK, SUBACK, UNSUBACK
  // CONNACK
  bool session_present;
  uint8_t return_code;
  // SUBACK: first return code (the bridge sends one filter per SUBSCRIBE)
  uint8_t granted_qos;
  // PUBLISH
  uint8_t qos;
  bool retain, dup;
  const char *topic;           // not NUL-terminated
  uint16_t topic_len;
  const uint8_t *payload;
  size_t payload_len;          // bytes available at payload
  size_t payload_total;        // declared payload length (> payload_len if truncated)
} mqtt_packet_t;

// Decode one packet. buf holds the first avail bytes of a packet whose total size
// (header + remaining) is total; avail < total only for an oversize PUBLISH whose
// tail was discarded. Returns true on success, false if malformed or unsupported.
bool mqtt_decode(const uint8_t *buf, size_t avail, size_t total, mqtt_packet_t *p);

#ifdef __cplusplus
}
#endif

#endif
