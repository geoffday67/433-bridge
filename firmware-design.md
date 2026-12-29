# MQTT bridge – firmware design

_Last updated 2026-11-29_

## Overall shape
- The 433 MHz protocol and MQTT are **separate protocols**. The radio side is its own publish/subscribe-style protocol with a client library; it is not a wrapped MQTT subset. Bridge logic translates between them.
- Layers: `lib/mqtt` (broker side, no radio knowledge) ↔ bridge logic ↔ radio protocol ↔ CC1101 driver (`radio.c` port).

## MQTT client (own implementation, not 256dpi/lwmqtt)
Rejected 256dpi `arduino-mqtt` (lwmqtt): publish/subscribe block in `lwmqtt_cycle_until` for up to the command timeout (default 1 s), unrelated acks are dropped while it waits (one request in flight per connection), and there's no thread safety and only one shared read buffer. The bridge needs several connections, each with several requests in flight and asynchronous completion.

MQTT 3.1.1, QoS 0/1 only. Files in `ESP32/`:
- `lib/mqtt/mqtt_codec.{h,c}`: pure C encode/decode, no I/O. Unit tests in `test/test_codec` (`pio test -e native`).
- `lib/mqtt/mqtt_session.{h,c}`: one non-blocking broker connection over BSD sockets (lwIP on ESP32, POSIX on a host).
  - Reconnect back-off 1 s doubling to 60 s.
  - In-flight table (default 8) for QoS 1 PUBLISH/SUBSCRIBE/UNSUBSCRIBE. Requests can be queued while disconnected; everything in flight is re-sent after each reconnect (PUBLISH with DUP).
  - `auto_puback` per session. When off, the owner calls `mqtt_session_puback(pid)`, so the PUBACK can wait for the radio client's ack.
  - Keep-alive PINGREQ; drops the connection if PINGRESP takes more than 10 s or the socket accepts no data for 10 s.
  - Oversize incoming messages (> rx_cap, default 1024) are delivered truncated and still acknowledged.
  - `getaddrinfo()` blocks, so the broker should be given as an IP address.
- `src/mqtt_task.{h,cpp}`: one FreeRTOS task (core 1, priority 3, 8 KB stack) owns every session. It uses `select()` with a 10 ms tick. Other tasks call `mqtt_open/publish/subscribe/puback(slot, …)`, which queue commands, and read results from `mqtt_next_event()`. Up to 8 slots.

Tested 2026-11-29 on Linux against mosquitto 2.0.18 (ASan/UBSan): connect/subscribe/QoS 0 and 1, truncation, in-flight limit, deferred PUBACK with redelivery after reconnect, will vs DISCONNECT, ping timeout (broker SIGSTOPped), broker restart with a queued publish, back-off timing. Now running on the ESP32 in the live bridge.

## Bridge's own session (slot 0, client ID `bridge`)
- `bridge/status`: retained `online`; will = retained `offline`.
- `bridge/boot`: retained JSON with the reset reason and free heap, published once per boot. The bridge is assumed always running, so any reboot should raise a notification (e.g. a home-automation rule on this topic).
- `bridge/cmd/echo` → echoed to `bridge/echo` (test).
- Broker address: `MQTT_BROKER_HOST` (plus optional `MQTT_BROKER_PORT`, `MQTT_USERNAME`, `MQTT_PASSWORD`) in `include/secret.h`.
