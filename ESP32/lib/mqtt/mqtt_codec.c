/*
 * MQTT 3.1.1 packet encoder/decoder. See mqtt_codec.h.
 */
#include "mqtt_codec.h"

#include <string.h>

// ---------------------------------------------------------------------------
// Writer helpers

typedef struct {
  uint8_t *p;
  uint8_t *end;
  bool ok;
} wr_t;

static void wr_u8(wr_t *w, uint8_t v) {
  if (w->p < w->end) {
    *w->p++ = v;
  } else {
    w->ok = false;
  }
}

static void wr_u16(wr_t *w, uint16_t v) {
  wr_u8(w, (uint8_t)(v >> 8));
  wr_u8(w, (uint8_t)v);
}

static void wr_bytes(wr_t *w, const void *src, size_t n) {
  if ((size_t)(w->end - w->p) >= n) {
    if (n) memcpy(w->p, src, n);
    w->p += n;
  } else {
    w->ok = false;
  }
}

// Length-prefixed string or binary field
static void wr_field(wr_t *w, const void *src, size_t n) {
  wr_u16(w, (uint16_t)n);
  wr_bytes(w, src, n);
}

static size_t varint_size(uint32_t v) {
  return v < 128u ? 1 : v < 16384u ? 2 : v < 2097152u ? 3 : 4;
}

static void wr_varint(wr_t *w, uint32_t v) {
  do {
    uint8_t b = v & 0x7F;
    v >>= 7;
    if (v) b |= 0x80;
    wr_u8(w, b);
  } while (v);
}

// Start a packet: fixed header byte and remaining length
static wr_t wr_begin(uint8_t *buf, size_t cap, uint8_t first, size_t rem) {
  wr_t w = {buf, buf + cap, rem <= MQTT_MAX_REMAINING_LEN && buf != NULL};
  if (w.ok) {
    wr_u8(&w, first);
    wr_varint(&w, (uint32_t)rem);
  }
  return w;
}

static size_t wr_end(const wr_t *w, const uint8_t *buf) {
  return w->ok ? (size_t)(w->p - buf) : 0;
}

static bool str_ok(const char *s) {
  return s != NULL && strlen(s) <= 0xFFFF;
}

static bool has_wildcard(const char *s) {
  return strchr(s, '+') != NULL || strchr(s, '#') != NULL;
}

// ---------------------------------------------------------------------------
// Encoders

size_t mqtt_enc_connect(uint8_t *buf, size_t cap, const mqtt_connect_t *c) {
  const char *user = c->username;
  uint8_t flags = 0;
  size_t rem;

  if (!str_ok(c->client_id)) return 0;
  // 3.1.1 [MQTT-3.1.3-7]: a zero-length client ID requires a clean session
  if (c->client_id[0] == '\0' && !c->clean_session) return 0;
  // [MQTT-3.1.2-22]: a password needs the username flag, so send an empty username
  if (c->password && !user) user = "";

  rem = 10 + 2 + strlen(c->client_id);
  if (c->clean_session) flags |= 0x02;
  if (c->will_topic) {
    if (!str_ok(c->will_topic) || c->will_topic[0] == '\0' || has_wildcard(c->will_topic)) return 0;
    if (c->will_qos > 1) return 0;
    flags |= 0x04 | (uint8_t)(c->will_qos << 3) | (c->will_retain ? 0x20 : 0);
    rem += 2 + strlen(c->will_topic) + 2 + c->will_len;
  }
  if (user) {
    if (!str_ok(user)) return 0;
    flags |= 0x80;
    rem += 2 + strlen(user);
  }
  if (c->password) {
    if (!str_ok(c->password)) return 0;
    flags |= 0x40;
    rem += 2 + strlen(c->password);
  }

  wr_t w = wr_begin(buf, cap, MQTT_CONNECT << 4, rem);
  wr_field(&w, "MQTT", 4);
  wr_u8(&w, 4);  // protocol level 4 = 3.1.1
  wr_u8(&w, flags);
  wr_u16(&w, c->keepalive_s);
  wr_field(&w, c->client_id, strlen(c->client_id));
  if (c->will_topic) {
    wr_field(&w, c->will_topic, strlen(c->will_topic));
    wr_field(&w, c->will_payload, c->will_len);
  }
  if (user) wr_field(&w, user, strlen(user));
  if (c->password) wr_field(&w, c->password, strlen(c->password));
  return wr_end(&w, buf);
}

size_t mqtt_publish_size(size_t topic_len, size_t payload_len, uint8_t qos) {
  size_t rem = 2 + topic_len + (qos ? 2 : 0) + payload_len;
  if (rem > MQTT_MAX_REMAINING_LEN) return 0;
  return 1 + varint_size((uint32_t)rem) + rem;
}

size_t mqtt_enc_publish(uint8_t *buf, size_t cap, const char *topic, const uint8_t *payload,
                        size_t len, uint8_t qos, bool retain, bool dup, uint16_t pid) {
  if (!str_ok(topic) || topic[0] == '\0' || has_wildcard(topic)) return 0;
  if (qos > 1 || (qos && pid == 0)) return 0;
  // [MQTT-3.3.1-2]: DUP must be 0 for QoS 0
  if (!qos) dup = false;
  if (len && !payload) return 0;

  size_t tlen = strlen(topic);
  size_t rem = 2 + tlen + (qos ? 2 : 0) + len;
  uint8_t first = (uint8_t)((MQTT_PUBLISH << 4) | (dup ? 0x08 : 0) | (qos << 1) | (retain ? 1 : 0));

  wr_t w = wr_begin(buf, cap, first, rem);
  wr_field(&w, topic, tlen);
  if (qos) wr_u16(&w, pid);
  wr_bytes(&w, payload, len);
  return wr_end(&w, buf);
}

size_t mqtt_enc_puback(uint8_t *buf, size_t cap, uint16_t pid) {
  if (pid == 0) return 0;
  wr_t w = wr_begin(buf, cap, MQTT_PUBACK << 4, 2);
  wr_u16(&w, pid);
  return wr_end(&w, buf);
}

size_t mqtt_enc_subscribe(uint8_t *buf, size_t cap, uint16_t pid, const char *filter, uint8_t qos) {
  if (pid == 0 || !str_ok(filter) || filter[0] == '\0' || qos > 1) return 0;
  size_t flen = strlen(filter);
  // [MQTT-3.8.1-1]: fixed header flags must be 0010
  wr_t w = wr_begin(buf, cap, (MQTT_SUBSCRIBE << 4) | 0x02, 2 + 2 + flen + 1);
  wr_u16(&w, pid);
  wr_field(&w, filter, flen);
  wr_u8(&w, qos);
  return wr_end(&w, buf);
}

size_t mqtt_enc_unsubscribe(uint8_t *buf, size_t cap, uint16_t pid, const char *filter) {
  if (pid == 0 || !str_ok(filter) || filter[0] == '\0') return 0;
  size_t flen = strlen(filter);
  // [MQTT-3.10.1-1]: fixed header flags must be 0010
  wr_t w = wr_begin(buf, cap, (MQTT_UNSUBSCRIBE << 4) | 0x02, 2 + 2 + flen);
  wr_u16(&w, pid);
  wr_field(&w, filter, flen);
  return wr_end(&w, buf);
}

size_t mqtt_enc_pingreq(uint8_t *buf, size_t cap) {
  wr_t w = wr_begin(buf, cap, MQTT_PINGREQ << 4, 0);
  return wr_end(&w, buf);
}

size_t mqtt_enc_disconnect(uint8_t *buf, size_t cap) {
  wr_t w = wr_begin(buf, cap, MQTT_DISCONNECT << 4, 0);
  return wr_end(&w, buf);
}

// ---------------------------------------------------------------------------
// Decoder

int mqtt_parse_header(const uint8_t *buf, size_t len, size_t *hdr_len, uint32_t *rem_len) {
  uint32_t v = 0;
  size_t i;

  for (i = 1; i <= 4; i++) {
    if (i >= len) return 0;
    v |= (uint32_t)(buf[i] & 0x7F) << (7 * (i - 1));
    if ((buf[i] & 0x80) == 0) {
      *hdr_len = i + 1;
      *rem_len = v;
      return 1;
    }
  }
  return -1;  // continuation bit set on the 4th length byte
}

static uint16_t rd_u16(const uint8_t *p) {
  return (uint16_t)((p[0] << 8) | p[1]);
}

bool mqtt_decode(const uint8_t *buf, size_t avail, size_t total, mqtt_packet_t *p) {
  size_t hdr;
  uint32_t rem;

  memset(p, 0, sizeof(*p));
  if (avail > total) avail = total;
  if (mqtt_parse_header(buf, avail, &hdr, &rem) != 1 || hdr + rem != total) return false;

  const uint8_t *b = buf + hdr;  // variable header
  p->type = (mqtt_type_t)(buf[0] >> 4);
  p->flags = buf[0] & 0x0F;

  if (p->type == MQTT_PUBLISH) {
    size_t off = 2;
    p->qos = (p->flags >> 1) & 3;
    p->retain = p->flags & 0x01;
    p->dup = (p->flags & 0x08) != 0;
    if (p->qos > 1) return false;  // QoS 2 not supported (and 3 is malformed)
    if (hdr + off > avail) return false;
    p->topic_len = rd_u16(b);
    p->topic = (const char *)b + 2;
    off += p->topic_len;
    if (p->qos) {
      if (hdr + off + 2 > avail) return false;
      p->pid = rd_u16(b + off);
      if (p->pid == 0) return false;
      off += 2;
    }
    if (p->topic_len == 0 || hdr + off > avail) return false;
    p->payload = b + off;
    p->payload_total = rem - off;
    p->payload_len = avail - hdr - off;
    return true;
  }

  // Everything else is small and must be complete
  if (avail != total) return false;

  switch (p->type) {
    case MQTT_CONNACK:
      if (rem != 2 || p->flags) return false;
      p->session_present = b[0] & 0x01;
      p->return_code = b[1];
      return true;
    case MQTT_PUBACK:
    case MQTT_UNSUBACK:
      if (rem != 2 || p->flags) return false;
      p->pid = rd_u16(b);
      return true;
    case MQTT_SUBACK:
      if (rem < 3 || p->flags) return false;
      p->pid = rd_u16(b);
      p->granted_qos = b[2];
      return true;
    case MQTT_PINGRESP:
      return rem == 0 && p->flags == 0;
    default:
      return false;  // client-to-server packets and QoS 2 flow are not expected
  }
}
