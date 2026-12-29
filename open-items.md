# MQTT bridge – open items

_Things deliberately deferred. Remove each one when it's done._

## Firmware
- **Wi-Fi supervisor** (deferred 2026-11-28). `connectWiFi()` currently runs once from `setup()` with `setAutoReconnect(false)`, so the bridge stays offline after any Wi-Fi drop. Needed:
  - Watch for `ARDUINO_EVENT_WIFI_STA_DISCONNECTED` (`WiFi.onEvent()`) or poll `WiFi.status()`.
  - On disconnect: tell the MQTT layer so it closes its sockets; back off (e.g. 5 s doubling to 60 s); call `connectWiFi()` again, which rescans and picks the strongest BSSID.
  - Declare the network up only once an IP has been obtained (GOT_IP).
  - Keep `setAutoReconnect(false)`: the library's auto-reconnect reuses the pinned channel/BSSID and retries with no back-off.
  - The initial `WiFi.disconnect()` was removed from `connectWiFi()` because on first boot the STA isn't started yet and it logs an error. On a repeat call the station may still be associated or mid-attempt, so the supervisor should disconnect first (only when `WiFi.getMode() != WIFI_OFF`) before calling `connectWiFi()`.
  - Note (2026-11-29): MQTT sessions already reconnect on their own with back-off, so the supervisor is only about Wi-Fi; it could optionally nudge sessions to retry at once after GOT_IP.

## On Air sign client
- **Low-battery warning** (deferred 2026-12-05). The sign runs from a 1S 18650 (TP4056 + protection module) with an MCP1700-3302 LDO feeding the E07 board. Two options:
  - Software only: measure VDD by converting the 1.024 V FVR with VREF+ = VDD (FVRCON.FVREN = 1, ADFVR = 01; ADCON1.PREF = 00; ADCON0.CHS = 011110). VDD = V_FVR × 1023 / ADRES, using the DIA calibration value FVRA1X for V_FVR. FVRRDY always reads 1, so wait the FVR stabilisation time from the electrical specs. Turn FVR and ADC off afterwards. Limitation: VDD stays at 3.3 V until the cell falls to ≈3.35 V (LDO dropout), so this only gives a "nearly empty" warning. Readings during TX or with the LEDs lit show dropout earlier.
  - Small hardware change for a real charge level: 1 MΩ / 1 MΩ divider from the cell to RA2 (pin 11, currently unconnected – wire to the SOIC pin), 100 nF from RA2 to GND (source impedance ≈500 kΩ vs the 10 kΩ recommended). ≈2 µA at 4.2 V. Convert against VDD and correct with the FVR reading.
  - Publish the result (or a low-battery flag) to a topic via the bridge.

## Radio protocol
The protocol itself is in `radio-protocol.md` (decided 2026-11-29). Deferred:
- **WAKE frames in the long preamble** (type 7 reserved). During a long preamble every WOR client in range stays in RX until the sync word (MCSM2.RX_TIME_QUAL = 1), so a message to one client wakes them all. At 17.1 mA RX (datasheet, 433 MHz, 250 kBaud) and an average 175 ms in RX (250 ms WOR, 300 ms preamble), that's ≈0.8 µAh per wake-up of another client: ≈28 mAh/year per client at 100 downlink messages a day. Idea (untested): the CC1101 sends preamble while the TX FIFO is empty, and can return to TX (preamble) after a packet, so the bridge could write a short WAKE frame every ~2 ms during the long preamble. A non-target client would go back to WOR after ≈2 ms; with a `ms_to_data` field the target could also switch its radio off until the PUB. Start with a plain long preamble and measure first.
- **Values still to set:** per-client limits (topics, filters, queued messages) and the bridge topic names for fault reports (delivery failure, truncation, LRU eviction).
- **Timings** in `radio-protocol.md` are initial values to tune on hardware.

## Future decisions
- **Subscribing in the version 2 PIC client library.** 2.0 is non-blocking but publishes only (see `onair-client.md` in the Claude project). To add: SUB, PING keep-alive (Timer0 while idle, shared with the ACK timeout and back-off; restart it after any exchange), WOR between exchanges, receiving and ACKing downlink PUBs, PENDING/MORE, and messages as events. Then port the On Air sign from `PIC/v1.3`. Watch the flash use.
- **Interrupt-driven serial output in the PIC clients.** A TX interrupt would empty the `rflog` buffer, so the main loop wouldn't have to call `log_service()`. Notes:
  - The app would still have to wait for `log_busy()` to clear before Sleep, which stops the UART clock.
  - From library 2.1 every app has an ISR with GIE on, so this only needs a `log_isr()` for the app to call, and `TX1IE` set while the buffer isn't empty.
- **More than one bridge, for coverage** (raised 2026-12-29; Geoff will first see whether it's needed). Not possible as things stand: frames don't say which bridge they're for, so both would ACK (colliding), publish everything twice, and fight over the same `rf-xxxx` MQTT client ID. It would need bridge IDs in the protocol, with the client registering with the strongest bridge. A separate test bridge is much easier: its own radio channel or sync word, MQTT client ID and status topics.
- **Radio client IDs.** Each bridge user must send a unique 16-bit ID with every packet. How a client gets its ID is up to the client implementation. Notes:
  - Uniqueness matters on the broker too: the ID forms the MQTT client ID (e.g. `rf-1a2b`), and [MQTT-3.1.4-2] makes the broker disconnect an existing client when another connects with the same ID.
  - The CC1101 has no serial number (PARTNUM/VERSION are the same on every chip).
  - The PIC16F15225 has a factory Microchip Unique Identifier: 9 words at 8100h–8108h in the DIA (datasheet table 9-3), "unverified unique identification". It's too long to send, and hashing it to 16 bits loses guaranteed uniqueness.
  - Idea: write the ID into the PIC code at build time. Assign it from a sequence rather than a random or truncated UUID, so uniqueness holds by construction (a random 16-bit ID gives about a 0.07% collision chance for 10 clients). MPLAB IPE's SQTP serialisation could write an incrementing number per device without rebuilding.
  - 0x0000 and 0xFFFF are reserved.
  - Subscribers need a stable ID; publish-only clients could use dynamically assigned ones.
