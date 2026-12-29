/*
 * Host unit tests for mqtt_codec: pio test -e native
 * Expected bytes are worked out by hand from the MQTT 3.1.1 specification.
 */
#include <string.h>
#include <unity.h>

#include "mqtt_codec.h"

static uint8_t buf[512];

void setUp(void) { memset(buf, 0xAA, sizeof(buf)); }
void tearDown(void) {}

#define CHECK_BYTES(exp, n)                        \
  do {                                             \
    TEST_ASSERT_EQUAL_UINT(sizeof(exp), (n));      \
    TEST_ASSERT_EQUAL_HEX8_ARRAY(exp, buf, sizeof(exp)); \
  } while (0)

static void test_small_packets(void) {
  static const uint8_t ping[] = {0xC0, 0x00};
  static const uint8_t disc[] = {0xE0, 0x00};
  static const uint8_t puback[] = {0x40, 0x02, 0x12, 0x34};
  CHECK_BYTES(ping, mqtt_enc_pingreq(buf, sizeof(buf)));
  CHECK_BYTES(disc, mqtt_enc_disconnect(buf, sizeof(buf)));
  CHECK_BYTES(puback, mqtt_enc_puback(buf, sizeof(buf), 0x1234));
  TEST_ASSERT_EQUAL_UINT(0, mqtt_enc_puback(buf, sizeof(buf), 0));
  TEST_ASSERT_EQUAL_UINT(0, mqtt_enc_puback(buf, 3, 1));
}

static void test_connect_minimal(void) {
  static const uint8_t exp[] = {0x10, 0x0D, 0x00, 0x04, 'M', 'Q', 'T', 'T', 0x04, 0x02,
                                0x00, 0x3C, 0x00, 0x01, 'c'};
  mqtt_connect_t c = {0};
  c.client_id = "c";
  c.keepalive_s = 60;
  c.clean_session = true;
  CHECK_BYTES(exp, mqtt_enc_connect(buf, sizeof(buf), &c));
  TEST_ASSERT_EQUAL_UINT(0, mqtt_enc_connect(buf, sizeof(exp) - 1, &c));
}

static void test_connect_full(void) {
  static const uint8_t exp[] = {
      0x10, 0x1F, 0x00, 0x04, 'M', 'Q', 'T', 'T', 0x04,
      0xEE,  // user, pass, will retain, will QoS 1, will, clean
      0x00, 0x1E,
      0x00, 0x01, 'c',
      0x00, 0x03, 's', '/', 't',
      0x00, 0x03, 'o', 'f', 'f',
      0x00, 0x02, 'u', 's',
      0x00, 0x02, 'p', 'w'};
  mqtt_connect_t c = {0};
  c.client_id = "c";
  c.username = "us";
  c.password = "pw";
  c.will_topic = "s/t";
  c.will_payload = (const uint8_t *)"off";
  c.will_len = 3;
  c.will_qos = 1;
  c.will_retain = true;
  c.keepalive_s = 30;
  c.clean_session = true;
  CHECK_BYTES(exp, mqtt_enc_connect(buf, sizeof(buf), &c));
}

static void test_connect_password_only(void) {
  // [MQTT-3.1.2-22]: password needs the username flag, so an empty username is sent
  static const uint8_t exp[] = {0x10, 0x13, 0x00, 0x04, 'M', 'Q', 'T', 'T', 0x04, 0xC0,
                                0x00, 0x0A, 0x00, 0x01, 'c', 0x00, 0x00, 0x00, 0x02, 'p', 'w'};
  mqtt_connect_t c = {0};
  c.client_id = "c";
  c.password = "pw";
  c.keepalive_s = 10;
  CHECK_BYTES(exp, mqtt_enc_connect(buf, sizeof(buf), &c));
}

static void test_connect_invalid(void) {
  mqtt_connect_t c = {0};
  c.client_id = "";
  c.clean_session = false;  // empty ID needs a clean session
  TEST_ASSERT_EQUAL_UINT(0, mqtt_enc_connect(buf, sizeof(buf), &c));
  c.client_id = "c";
  c.will_topic = "a/#";  // wildcard in will topic
  TEST_ASSERT_EQUAL_UINT(0, mqtt_enc_connect(buf, sizeof(buf), &c));
}

static void test_publish(void) {
  static const uint8_t q0[] = {0x31, 0x05, 0x00, 0x01, 't', 'h', 'i'};
  static const uint8_t q1[] = {0x3A, 0x06, 0x00, 0x01, 't', 0x00, 0x0A, 'x'};
  CHECK_BYTES(q0, mqtt_enc_publish(buf, sizeof(buf), "t", (const uint8_t *)"hi", 2, 0, true, false, 0));
  CHECK_BYTES(q1, mqtt_enc_publish(buf, sizeof(buf), "t", (const uint8_t *)"x", 1, 1, false, true, 10));
  TEST_ASSERT_EQUAL_UINT(sizeof(q1), mqtt_publish_size(1, 1, 1));

  // DUP is cleared for QoS 0
  mqtt_enc_publish(buf, sizeof(buf), "t", NULL, 0, 0, false, true, 0);
  TEST_ASSERT_EQUAL_HEX8(0x30, buf[0]);

  // mqtt_set_dup on an encoded QoS 1 packet
  mqtt_enc_publish(buf, sizeof(buf), "t", NULL, 0, 1, false, false, 1);
  mqtt_set_dup(buf);
  TEST_ASSERT_EQUAL_HEX8(0x3A, buf[0]);
}

static void test_publish_invalid(void) {
  TEST_ASSERT_EQUAL_UINT(0, mqtt_enc_publish(buf, sizeof(buf), "a/+", NULL, 0, 0, false, false, 0));
  TEST_ASSERT_EQUAL_UINT(0, mqtt_enc_publish(buf, sizeof(buf), "a/#", NULL, 0, 0, false, false, 0));
  TEST_ASSERT_EQUAL_UINT(0, mqtt_enc_publish(buf, sizeof(buf), "", NULL, 0, 0, false, false, 0));
  TEST_ASSERT_EQUAL_UINT(0, mqtt_enc_publish(buf, sizeof(buf), "t", NULL, 0, 2, false, false, 1));
  TEST_ASSERT_EQUAL_UINT(0, mqtt_enc_publish(buf, sizeof(buf), "t", NULL, 0, 1, false, false, 0));
}

static void test_publish_two_byte_length(void) {
  uint8_t payload[200];
  memset(payload, 'p', sizeof(payload));
  // remaining = 2 + 1 + 200 = 203 = 0xCB -> varint CB 01
  size_t n = mqtt_enc_publish(buf, sizeof(buf), "t", payload, sizeof(payload), 0, false, false, 0);
  TEST_ASSERT_EQUAL_UINT(1 + 2 + 203, n);
  TEST_ASSERT_EQUAL_HEX8(0xCB, buf[1]);
  TEST_ASSERT_EQUAL_HEX8(0x01, buf[2]);
  TEST_ASSERT_EQUAL_UINT(n, mqtt_publish_size(1, 200, 0));
}

static void test_subscribe_unsubscribe(void) {
  static const uint8_t sub[] = {0x82, 0x08, 0x00, 0x01, 0x00, 0x03, 'a', '/', '#', 0x01};
  static const uint8_t unsub[] = {0xA2, 0x07, 0x00, 0x02, 0x00, 0x03, 'a', '/', '#'};
  CHECK_BYTES(sub, mqtt_enc_subscribe(buf, sizeof(buf), 1, "a/#", 1));
  CHECK_BYTES(unsub, mqtt_enc_unsubscribe(buf, sizeof(buf), 2, "a/#"));
  TEST_ASSERT_EQUAL_UINT(0, mqtt_enc_subscribe(buf, sizeof(buf), 1, "a", 2));
  TEST_ASSERT_EQUAL_UINT(0, mqtt_enc_subscribe(buf, sizeof(buf), 0, "a", 1));
}

static void test_parse_header(void) {
  size_t hdr;
  uint32_t rem;
  static const uint8_t l0[] = {0xD0, 0x00};
  static const uint8_t l128[] = {0x30, 0x80, 0x01};
  static const uint8_t l16383[] = {0x30, 0xFF, 0x7F};
  static const uint8_t l2097152[] = {0x30, 0x80, 0x80, 0x80, 0x01};
  static const uint8_t lmax[] = {0x30, 0xFF, 0xFF, 0xFF, 0x7F};
  static const uint8_t bad[] = {0x30, 0xFF, 0xFF, 0xFF, 0xFF, 0x01};

  TEST_ASSERT_EQUAL_INT(1, mqtt_parse_header(l0, 2, &hdr, &rem));
  TEST_ASSERT_EQUAL_UINT(2, hdr);
  TEST_ASSERT_EQUAL_UINT32(0, rem);
  TEST_ASSERT_EQUAL_INT(1, mqtt_parse_header(l128, 3, &hdr, &rem));
  TEST_ASSERT_EQUAL_UINT32(128, rem);
  TEST_ASSERT_EQUAL_INT(1, mqtt_parse_header(l16383, 3, &hdr, &rem));
  TEST_ASSERT_EQUAL_UINT32(16383, rem);
  TEST_ASSERT_EQUAL_INT(1, mqtt_parse_header(l2097152, 5, &hdr, &rem));
  TEST_ASSERT_EQUAL_UINT(5, hdr);
  TEST_ASSERT_EQUAL_UINT32(2097152, rem);
  TEST_ASSERT_EQUAL_INT(1, mqtt_parse_header(lmax, 5, &hdr, &rem));
  TEST_ASSERT_EQUAL_UINT32(268435455u, rem);
  TEST_ASSERT_EQUAL_INT(-1, mqtt_parse_header(bad, sizeof(bad), &hdr, &rem));
  // Incomplete
  TEST_ASSERT_EQUAL_INT(0, mqtt_parse_header(l128, 1, &hdr, &rem));
  TEST_ASSERT_EQUAL_INT(0, mqtt_parse_header(l128, 2, &hdr, &rem));
}

static void test_decode_acks(void) {
  mqtt_packet_t p;
  static const uint8_t connack_sp[] = {0x20, 0x02, 0x01, 0x00};
  static const uint8_t connack_refused[] = {0x20, 0x02, 0x00, 0x05};
  static const uint8_t puback[] = {0x40, 0x02, 0x00, 0x07};
  static const uint8_t suback[] = {0x90, 0x03, 0x00, 0x08, 0x80};
  static const uint8_t unsuback[] = {0xB0, 0x02, 0x00, 0x09};
  static const uint8_t pingresp[] = {0xD0, 0x00};
  static const uint8_t bad_flags[] = {0x41, 0x02, 0x00, 0x07};

  TEST_ASSERT_TRUE(mqtt_decode(connack_sp, 4, 4, &p));
  TEST_ASSERT_EQUAL(MQTT_CONNACK, p.type);
  TEST_ASSERT_TRUE(p.session_present);
  TEST_ASSERT_EQUAL_UINT8(0, p.return_code);
  TEST_ASSERT_TRUE(mqtt_decode(connack_refused, 4, 4, &p));
  TEST_ASSERT_FALSE(p.session_present);
  TEST_ASSERT_EQUAL_UINT8(MQTT_CONNACK_NOT_AUTHORISED, p.return_code);
  TEST_ASSERT_TRUE(mqtt_decode(puback, 4, 4, &p));
  TEST_ASSERT_EQUAL(MQTT_PUBACK, p.type);
  TEST_ASSERT_EQUAL_UINT16(7, p.pid);
  TEST_ASSERT_TRUE(mqtt_decode(suback, 5, 5, &p));
  TEST_ASSERT_EQUAL(MQTT_SUBACK, p.type);
  TEST_ASSERT_EQUAL_UINT16(8, p.pid);
  TEST_ASSERT_EQUAL_HEX8(MQTT_SUBACK_FAILURE, p.granted_qos);
  TEST_ASSERT_TRUE(mqtt_decode(unsuback, 4, 4, &p));
  TEST_ASSERT_EQUAL(MQTT_UNSUBACK, p.type);
  TEST_ASSERT_TRUE(mqtt_decode(pingresp, 2, 2, &p));
  TEST_ASSERT_EQUAL(MQTT_PINGRESP, p.type);
  TEST_ASSERT_FALSE(mqtt_decode(bad_flags, 4, 4, &p));
  TEST_ASSERT_FALSE(mqtt_decode(puback, 4, 5, &p));  // length mismatch
}

static void test_decode_publish(void) {
  mqtt_packet_t p;
  size_t n = mqtt_enc_publish(buf, sizeof(buf), "a/b", (const uint8_t *)"hello", 5, 1, true, true, 42);

  TEST_ASSERT_TRUE(mqtt_decode(buf, n, n, &p));
  TEST_ASSERT_EQUAL(MQTT_PUBLISH, p.type);
  TEST_ASSERT_EQUAL_UINT8(1, p.qos);
  TEST_ASSERT_TRUE(p.retain);
  TEST_ASSERT_TRUE(p.dup);
  TEST_ASSERT_EQUAL_UINT16(42, p.pid);
  TEST_ASSERT_EQUAL_UINT16(3, p.topic_len);
  TEST_ASSERT_EQUAL_MEMORY("a/b", p.topic, 3);
  TEST_ASSERT_EQUAL_UINT(5, p.payload_len);
  TEST_ASSERT_EQUAL_UINT(5, p.payload_total);
  TEST_ASSERT_EQUAL_MEMORY("hello", p.payload, 5);

  // Truncated: only the first n - 2 bytes kept
  TEST_ASSERT_TRUE(mqtt_decode(buf, n - 2, n, &p));
  TEST_ASSERT_EQUAL_UINT(3, p.payload_len);
  TEST_ASSERT_EQUAL_UINT(5, p.payload_total);

  // Truncated inside the topic: cannot decode
  TEST_ASSERT_FALSE(mqtt_decode(buf, 5, n, &p));

  // QoS 2 is rejected
  buf[0] = 0x34;
  TEST_ASSERT_FALSE(mqtt_decode(buf, n, n, &p));

  // QoS 1 with packet ID 0 is malformed
  n = mqtt_enc_publish(buf, sizeof(buf), "t", NULL, 0, 1, false, false, 1);
  buf[n - 1] = 0;
  TEST_ASSERT_FALSE(mqtt_decode(buf, n, n, &p));
}

int main(int argc, char **argv) {
  (void)argc;
  (void)argv;
  UNITY_BEGIN();
  RUN_TEST(test_small_packets);
  RUN_TEST(test_connect_minimal);
  RUN_TEST(test_connect_full);
  RUN_TEST(test_connect_password_only);
  RUN_TEST(test_connect_invalid);
  RUN_TEST(test_publish);
  RUN_TEST(test_publish_invalid);
  RUN_TEST(test_publish_two_byte_length);
  RUN_TEST(test_subscribe_unsubscribe);
  RUN_TEST(test_parse_header);
  RUN_TEST(test_decode_acks);
  RUN_TEST(test_decode_publish);
  return UNITY_END();
}
