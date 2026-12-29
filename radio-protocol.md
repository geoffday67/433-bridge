# MQTT bridge – 433 MHz radio protocol

_Decided 2026-11-29. Implemented in the bridge (`ESP32/src/rf_bridge.cpp`) and the PIC client library (1.x all but UNSUB; 2.x publishes only so far). This is the only copy; the Claude project just points here._

## Principles
- **Reliability wins over battery life.** Recharging a unit a little more often is better than random failures. Where a choice trades delivery reliability for a small power saving, take reliability.
- Its own protocol with publish/subscribe-like capabilities, not a strict MQTT subset. The bridge translates to and from MQTT; the broker sees an ordinary MQTT client per radio client.
- **Radio-agnostic.** The protocol uses no radio-specific packet features (e.g. no CC1101 hardware address byte), so it can run over another radio type later. What it needs from a radio is listed under "Radio link requirements"; how each is provided belongs in that radio's driver.
- Star network: every frame is between one client and the bridge. The bridge is never addressed, so each frame carries a single client ID.
- Everything is acknowledged. Radio traffic, and above all long-preamble wake-ups, is kept to a minimum where that costs no reliability.
- QoS 0 messages arriving from the broker (a publisher used QoS 0) are delivered over radio in the same way. The radio client isn't told their origin, and there's no PUBACK to send.
- **Bridge reboots are rare** (the bridge will probably be UPS-protected); a reboot is a fault to be notified about (`bridge/boot`). It's enough that the system recovers gracefully afterwards: messages in transit during a reboot may be lost, and the battery cost of clients re-registering doesn't matter. Bridge state is therefore RAM-only, with no persistence.
- No fragmentation. Topic strings are sent once per client boot; after that messages carry a 1-byte index.

## Radio link requirements
The protocol assumes the radio driver provides:
- **Variable-length frames** with a known payload length, up to a maximum `MAX_FRAME`.
- **Integrity checking**: corrupted frames are dropped, never delivered. (CC1101: hardware CRC. A radio without one would need a CRC added in its driver.)
- **A way to wake a sleeping receiver**, with the sleep interval given by the client's `wake_ms`. (CC1101: WOR on the client, long preamble from the bridge.)
- **Clear-channel assessment** before transmitting (preferred; random back-off alone would also work).

### CC1101 implementation
Unchanged from the ported Advent Lights `radio.c` table (see `hardware-decisions.md`): 433.92 MHz, GFSK, 250 kBaud, variable length with `MAX_FRAME` = 61 bytes, hardware CRC. Hardware address checking is not used (PKTCTRL1.ADR_CHK = 0).

Airtime: 32 µs per byte. A full frame (4 preamble + 4 sync + 1 length + 61 + 2 CRC) is ≈2.3 ms; an ACK is ≈0.5 ms. The long preamble that wakes a sleeping client (≈300 ms) costs far more than everything else.

## Frame format
All multi-byte fields are big-endian. The radio driver handles length and integrity; the frame payload is:

| Offset | Size | Field |
|---|---|---|
| 0 | 2 | Client ID (always the client end). 0x0000 and 0xFFFF are reserved. |
| 2 | 1 | Type (bits 7–4), flags (bits 3–0). Flag bit 3 = **DN** (bridge → client). |
| 3 | 1 | Sequence number (8-bit, wrapping, per client per direction). In an ACK, the seq being acknowledged. |
| 4 | … | Type-specific body |

Strings (topics, filters) are UTF-8 with no length byte or terminator; their length comes from the frame length. Maximum `MAX_FRAME` − 5 bytes (56 on the CC1101: 4 header + 1 idx). The maximum PUB payload is the same; an empty payload is allowed. All clients and the bridge on one radio network must use the same `MAX_FRAME`.

## Message types

| Type | Name | Dir | Body | Flags (bits 2–0) |
|---|---|---|---|---|
| 0 | HELLO | ↑ | ver (1) = 1, wake_ms (2) | – |
| 1 | TOPIC | ↑ | idx (1), topic | – |
| 2 | SUB | ↑ | idx (1), filter | – |
| 3 | UNSUB | ↑ | idx (1) | – |
| 4 | PUB | ↑↓ | idx (1), payload | ↑: bit 0 RETAIN. ↓: bit 0 RETAINED, bit 1 TRUNC, bit 2 MORE |
| 5 | PING | ↑ | – | – |
| 6 | ACK | ↑↓ | status (1) | ↓: bit 2 PENDING |
| 7 | WAKE | ↓ | reserved (see open items) | – |

- **HELLO**: sent at client boot. Clears everything the bridge holds for this ID (topics, subscriptions, sequence tracking) and closes its broker slot. `wake_ms` is the client's wake (on CC1101, WOR) interval and sets how long the bridge's wake-up lasts; 0 = poll-only (the bridge never wakes it; messages wait for its next uplink).
- **TOPIC**: declares publish topic `idx`.
- **SUB / UNSUB**: subscribe to / unsubscribe from filter `idx`. Downlink PUBs carry the subscription `idx`.
- **PUB**: uplink `idx` is a TOPIC index; downlink `idx` is a SUB index.
- **PING**: keep-alive, and a poll for pending messages. **Subscribers must PING periodically** (interval chosen by the client): a subscriber that only listens learns of a bridge reboot from its PING, so the interval bounds its recovery time.
- **ACK** status codes: 0 OK, 1 UNKNOWN_CLIENT, 2 UNKNOWN_IDX, 3 REJECTED (e.g. invalid topic or filter, per-client limit exceeded), 4 BUSY (retry later). ACKs are not themselves acknowledged.

## Topic indices
- Each client numbers its own publish topics and subscription filters (two separate index spaces, 0–255). The indices are compile-time constants in the client firmware, e.g. the position in a `const char *` array in flash, so the client keeps no topic state in RAM.
- The client declares them after HELLO with TOPIC and SUB. The bridge stores them keyed by (client ID, index), so different clients can use the same index for different topics. The bridge assigns nothing.
- Example, client 0x0012:
  - boot: `HELLO`, `TOPIC 0 = "garden/temp"`, `TOPIC 1 = "garden/humidity"`, `SUB 0 = "garden/heater/set"`
  - publish: `00 12 | 40 | 07 | 00 | "21.5"` → bridge publishes `21.5` to `garden/temp`
  - downlink: a message on `garden/heater/set` → `00 12 | 48 | 3A | 00 | "on"`
- Wildcard filters: the client is told which subscription matched (its idx), not the actual topic. If several of a client's filters match, the bridge uses the first match (lowest idx). A client that needs to tell topics apart uses separate non-wildcard subscriptions.
- Compared with MQTT-SN: its gateway assigns topic IDs (REGISTER/REGACK, a round trip each, and state the client must keep), its sleeping clients poll rather than being woken, and its headers carry no client ID because it expects the network layer to provide addressing. Its concepts were borrowed, not its wire format.

## Exchanges

### Uplink
- The bridge is always in RX, so client frames need no wake-up (short preamble on the CC1101). The client uses CCA before transmitting.
- The bridge ACKs on receipt, not after the broker's PUBACK; from then on the bridge is responsible for the message (the MQTT session holds it in flight and resends after a reconnect). Messages are lost only if the bridge reboots, which is accepted (see Principles).
- The client listens briefly for the ACK. If it has PENDING set, the client stays in RX and the bridge sends its queued downlink PUBs straight away with no wake-up. Any uplink therefore collects pending messages, and PING does so on purpose.

### Downlink to a sleeping client
- Wake-up lasting `wake_ms` + 50 ms (CC1101: long preamble; Advent Lights uses 250 ms WOR, 300 ms preamble), then PUB.
- Further queued messages: MORE set; each next PUB follows the previous ACK with no wake-up. Batches are stop-and-wait, one ACK per message.
- Delivery is in order per client.
- Failure: 3 attempts, each with a wake-up. After that the message is held until the client's next uplink (delivered via PENDING) and the failure is reported on a bridge topic (name TBD). The broker PUBACK stays withheld until the radio ACK arrives.
- Messages from the broker longer than the maximum PUB payload are truncated, sent with TRUNC set, and reported on a bridge topic.

### Duplicates and recovery
- The receiver remembers the last seq from its peer; a repeated seq is ACKed again with the same status and not processed again (except BUSY, which isn't remembered, so a retry is processed). After HELLO the bridge's downlink seq for that client restarts at 0. The client's uplink seq carries on through HELLO, and the bridge processes every HELLO whatever its seq.
- UNKNOWN_CLIENT or UNKNOWN_IDX: the client re-sends HELLO, TOPIC×n and SUB×m from its constants, then retries the original message. This is how clients recover from a bridge reboot; the bridge stores nothing.

### Initial timings (CC1101; to tune on hardware)
| Parameter | Value |
|---|---|
| Client waits for bridge ACK | 10 ms |
| Bridge waits for client ACK | 10 ms |
| Client stays in RX after PENDING or MORE | 20 ms |
| Uplink attempts | 3, CCA before each |
| Uplink back-off | random 350–700 ms (longer than a wake-up, during which the bridge can't hear) |

## Bridge side

| Radio | MQTT |
|---|---|
| HELLO | Drop the client's state; close its slot (clean session) |
| TOPIC | Store the mapping only |
| SUB / UNSUB | SUBSCRIBE / UNSUBSCRIBE at QoS 1, opening the slot if needed |
| PUB ↑ | PUBLISH at QoS 1 to the stored topic |
| Broker PUBLISH | Match the topic against the client's filters (`+`, `#`) to find idx; downlink PUB; `mqtt_session_puback()` when the radio ACK arrives |

- MQTT client ID: `rf-` + client ID in hex (e.g. `rf-0012`). [MQTT-3.1.4-2] makes the broker disconnect an existing client when another connects with the same ID, so radio IDs must be unique.
- Client state (topic and filter tables, sequence numbers, downlink queue) is held in RAM only, by design (see Principles). All broker sessions are clean sessions. Per-client limits on topics, filters and queued messages are bridge configuration constants (values TBD); exceeding one gives REJECTED or BUSY.
- **One broker session (slot) per radio client.** Radio-client sessions use `auto_puback = false`.
  - Free a client's slot as soon as (a) nothing is in transit to or from the broker (including messages awaiting radio delivery) and (b) it has no active subscriptions. Publish-only clients therefore connect per publish; the extra CONNECT/DISCONNECT is acceptable.
  - Running out of slots indicates a design fault (probably a dead subscriber). Then evict the least recently used slot, measured by radio activity from the client, and report it.
  - Stay at `MQTT_MAX_SESSIONS` = 8 (slot 0 is the bridge's own) and see whether it's a problem. The stock Arduino core allows about 15 (16 lwIP sockets).
