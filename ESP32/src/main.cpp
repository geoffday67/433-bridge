/*
 * MQTT bridge - ESP32 DevKitV1 (ESP32-WROOM-32).
 *
 * Bring-up: connect to Wi-Fi, then open the bridge's own MQTT session (slot 0):
 *   bridge/status  retained "online"; the broker sets "offline" (will) if the bridge drops
 *   bridge/boot    retained, published once per boot with the reset reason
 *   bridge/cmd/echo  anything published here is echoed to bridge/echo
 * Then start the radio protocol bridge (rf_bridge), if the radio initialised.
 */
#include <Arduino.h>
#include <WiFi.h>
#include <WiFiClient.h>
#include <esp_system.h>

#include "mqtt_task.h"
#include "radio.h"
#include "rf_bridge.h"
#include "secret.h"

#define SERIAL_BAUD 115200  // Same as the ROM boot log, so both are readable

// Broker settings: add MQTT_BROKER_HOST (and MQTT_USERNAME / MQTT_PASSWORD if the
// broker needs them) to include/secret.h. An IP address avoids a blocking DNS lookup.
#ifndef MQTT_BROKER_HOST
#error "Add #define MQTT_BROKER_HOST \"<broker IP address>\" to include/secret.h"
#endif
#ifndef MQTT_BROKER_PORT
#define MQTT_BROKER_PORT 1883
#endif
#ifndef MQTT_USERNAME
#define MQTT_USERNAME NULL
#endif
#ifndef MQTT_PASSWORD
#define MQTT_PASSWORD NULL
#endif

#define BRIDGE_SLOT 0
#define BRIDGE_CLIENT_ID "433bridge"
#define TOPIC_STATUS "bridge/status"
#define TOPIC_BOOT "bridge/boot"
#define TOPIC_CMD "bridge/cmd/#"
#define TOPIC_ECHO_IN "bridge/cmd/echo"
#define TOPIC_ECHO_OUT "bridge/echo"

// TODO: Wi-Fi supervisor (deferred). connectWiFi() only runs once from setup(), so the
// bridge stays offline after a Wi-Fi drop. See open-items.md in the project.
bool connectWiFi() {
  unsigned long start;
  int count, n, max_rssi, network;
  bool result = false;

  WiFi.setHostname("bridge");
  WiFi.mode(WIFI_STA);
  WiFi.setSleep(false);
  WiFi.persistent(false);
  WiFi.setAutoReconnect(false);

  Serial.print("Scanning ... ");
  start = millis();
  count = WiFi.scanNetworks(false, false, false, 300, 0, WIFI_USERNAME);
  Serial.printf("%d networks found in %lu ms\n", count, millis() - start);

  max_rssi = -999;
  network = -1;
  for (n = 0; n < count; n++) {
    if (WiFi.RSSI(n) > max_rssi) {
      max_rssi = WiFi.RSSI(n);
      network = n;
    }
  }
  if (network == -1) {
    Serial.println("No usable network found");
    goto exit;
  }

  WiFi.begin(WIFI_USERNAME, WIFI_PASSWORD, WiFi.channel(network), WiFi.BSSID(network));
  WiFi.scanDelete();
  Serial.print("Connecting WiFi ...");
  start = millis();
  while (WiFi.status() != WL_CONNECTED) {
    if (millis() - start > 10000) {
      Serial.println(" timed out connecting to access point");
      WiFi.disconnect();
      goto exit;
    }
    Serial.print(".");
    delay(500);
  }
  WiFi.setSleep(false);

  Serial.println();
  Serial.printf("Connected as %s to access point %s with RSSI %d\n", WiFi.localIP().toString().c_str(), WiFi.BSSIDstr().c_str(), WiFi.RSSI());

  result = true;

exit:
  return result;
}

static const char *resetReason() {
  switch (esp_reset_reason()) {
    case ESP_RST_POWERON: return "power-on";
    case ESP_RST_EXT: return "external reset";
    case ESP_RST_SW: return "software reset";
    case ESP_RST_PANIC: return "panic";
    case ESP_RST_INT_WDT: return "interrupt watchdog";
    case ESP_RST_TASK_WDT: return "task watchdog";
    case ESP_RST_WDT: return "other watchdog";
    case ESP_RST_DEEPSLEEP: return "deep sleep wake";
    case ESP_RST_BROWNOUT: return "brownout";
    case ESP_RST_SDIO: return "SDIO reset";
    default: return "unknown";
  }
}

static void bridgeHandler(uint8_t slot, const mqtt_event_t *ev, void *user);

void startBridgeSession() {
  static const char offline[] = "offline";
  char boot[96];
  mqtt_cfg_t cfg;

  memset(&cfg, 0, sizeof(cfg));
  cfg.host = MQTT_BROKER_HOST;
  cfg.port = MQTT_BROKER_PORT;
  cfg.client_id = BRIDGE_CLIENT_ID;
  cfg.username = MQTT_USERNAME;
  cfg.password = MQTT_PASSWORD;
  cfg.will_topic = TOPIC_STATUS;
  cfg.will_payload = (const uint8_t *)offline;
  cfg.will_len = sizeof(offline) - 1;
  cfg.will_qos = 1;
  cfg.will_retain = true;
  cfg.keepalive_s = 30;
  cfg.clean_session = true;
  cfg.auto_puback = true;

  if (!mqtt_task_start() || mqtt_open(BRIDGE_SLOT, &cfg, bridgeHandler, NULL) != MQTT_OK) {
    Serial.println("MQTT start failed");
    return;
  }
  // QoS 1 requests are held until the session connects, so this is sent on the first
  // connection even if the broker is not reachable yet.
  int n = snprintf(boot, sizeof(boot), "{\"reason\":\"%s\",\"heap\":%u}", resetReason(),
                   (unsigned)ESP.getFreeHeap());
  mqtt_publish(BRIDGE_SLOT, TOPIC_BOOT, boot, n, 1, true, 0);
}

// Handler for the bridge's own slot. Runs in the MQTT task, so it must not block.
// The Serial logging is fine at test rates, but Serial.printf() waits once the UART
// buffer is full, which would hold up every slot.
static void bridgeHandler(uint8_t slot, const mqtt_event_t *ev, void *user) {
  (void)user;
  mqtt_err_t err;

  switch (ev->type) {
    case MQTT_EV_CONNECTED:
      Serial.printf("MQTT[%u] connected, session present %d\n", slot, ev->session_present);
      // Called from the handler, so these go straight to the session
      err = mqtt_publish(slot, TOPIC_STATUS, "online", 6, 1, true, 0);
      if (err != MQTT_OK) Serial.printf("MQTT[%u] status publish failed: %s\n", slot, mqtt_err_str(err));
      // Clean session: subscriptions have to be renewed on every connect
      err = mqtt_subscribe(slot, TOPIC_CMD, 1, 0);
      if (err != MQTT_OK) Serial.printf("MQTT[%u] subscribe failed: %s\n", slot, mqtt_err_str(err));
      break;
    case MQTT_EV_DISCONNECTED:
      Serial.printf("MQTT[%u] disconnected: %s (CONNACK code %u)\n", slot,
                    mqtt_err_str(ev->err), ev->connack_code);
      break;
    case MQTT_EV_MESSAGE:
      Serial.printf("MQTT[%u] %.*s: %.*s%s\n", slot, (int)ev->topic_len, ev->topic,
                    (int)ev->payload_len, (const char *)ev->payload,
                    ev->truncated ? " (truncated)" : "");
      if (mqtt_topic_is(ev, TOPIC_ECHO_IN)) {
        err = mqtt_publish(slot, TOPIC_ECHO_OUT, ev->payload, ev->payload_len, 1, false, 0);
        if (err != MQTT_OK) Serial.printf("MQTT[%u] echo failed: %s\n", slot, mqtt_err_str(err));
      }
      break;
    case MQTT_EV_PUBACK:
      Serial.printf("MQTT[%u] PUBACK pid %u\n", slot, ev->pid);
      break;
    case MQTT_EV_SUBACK:
      Serial.printf("MQTT[%u] SUBACK pid %u, granted QoS 0x%02x\n", slot, ev->pid,
                    ev->granted_qos);
      break;
    case MQTT_EV_UNSUBACK:
      Serial.printf("MQTT[%u] UNSUBACK pid %u\n", slot, ev->pid);
      break;
    case MQTT_EV_REJECTED:
      Serial.printf("MQTT[%u] request ref %lu rejected: %s\n", slot, (unsigned long)ev->ref,
                    mqtt_err_str(ev->err));
      break;
  }
}

static void printRadioHealth() {
  radio_health_t h;
  radio_err_t err = radio_health(&h);

  Serial.printf("Radio health: %s, PARTNUM 0x%02X VERSION 0x%02X, state %s", radio_err_str(err),
                h.partnum, h.version, radio_state_str(h.marcstate));
  if (h.mismatches) {
    Serial.printf(", %u register(s) wrong, first 0x%02X = 0x%02X (expected 0x%02X)",
                  h.mismatches, h.bad_addr, h.bad_read, h.bad_expected);
  }
  Serial.println();
}

void setup() {
  Serial.begin(SERIAL_BAUD);

  Serial.println();
  Serial.println(F("MQTT bridge"));
  Serial.printf("Chip %s rev %d, %d cores, %u MHz\r\n",
                ESP.getChipModel(), ESP.getChipRevision(), ESP.getChipCores(),
                (unsigned)ESP.getCpuFreqMHz());
  Serial.printf("Flash %u KB, free heap %u bytes\r\n",
                (unsigned)(ESP.getFlashChipSize() / 1024), (unsigned)ESP.getFreeHeap());

  radio_err_t rerr = radio_init();
  Serial.printf("Radio init: %s\n", radio_err_str(rerr));
  printRadioHealth();

  connectWiFi();
  startBridgeSession();

  if (rerr == RADIO_OK) {
    rf_bridge_cfg_t rf = { MQTT_BROKER_HOST, MQTT_BROKER_PORT, MQTT_USERNAME, MQTT_PASSWORD };
    if (!rf_bridge_start(&rf)) Serial.println("Radio bridge start failed");
  } else {
    Serial.println("Radio bridge not started: radio fault");
  }
}

unsigned long last_message = 0;

// Test: publish every 3 s from loop(), i.e. from a task other than the MQTT task.
// The PUBACK (or a rejection) arrives at bridgeHandler.
void loop() {
  vTaskDelete(NULL);
}
