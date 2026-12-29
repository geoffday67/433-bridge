/*
 * Radio protocol bridge (radio-protocol.md): one task that owns the radio, keeps the
 * registry of radio clients, and maps their HELLO/TOPIC/SUB/UNSUB/PUB/PING frames to
 * MQTT, with one broker session (slot) per client while it needs one.
 *
 * Client state is RAM-only by design; after a bridge reboot clients recover through
 * UNKNOWN_CLIENT. Faults (failed deliveries, truncation, dropped messages, evictions,
 * radio faults) are published on RF_FAULT_TOPIC "<kind>" through the bridge's own
 * session in slot 0.
 */
#pragma once

#include <Arduino.h>

// Per-client limits and fault topic names: radio-protocol.md leaves these TBD, so these
// are starting values.
#define RF_MAX_CLIENTS      64      // Registered radio clients (with or without a slot)
#define RF_MAX_TOPICS       16      // Publish topics per client
#define RF_MAX_SUBS         8       // Subscriptions per client
#define RF_MAX_QUEUE        20      // Downlink messages queued per client
#define RF_FAULT_TOPIC      "bridge/fault/"   // + delivery, truncated, dropped, evicted, subscribe, radio

#define RF_TASK_CORE        1
#define RF_TASK_PRIORITY    5       // Above the MQTT task (3): ACKs are due within 10 ms
#define RF_TASK_STACK       8192

typedef struct {
  const char *host;      // Broker, as for the bridge's own session
  uint16_t port;
  const char *username;  // NULL = none
  const char *password;  // NULL = none
} rf_bridge_cfg_t;

// Start the bridge task. Call after radio_init() succeeded and after mqtt_task_start().
// Slot 0 must be the bridge's own session (fault reports go there); slots
// 1..MQTT_MAX_SESSIONS-1 are used for radio clients.
bool rf_bridge_start(const rf_bridge_cfg_t *cfg);
