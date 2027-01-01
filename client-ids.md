# MQTT bridge – radio client IDs

_The only list of client IDs. Add a client here, and commit it, before building its firmware._

**Next free: `0x0A07`**

| ID | Client | Project |
|---|---|---|
| `0x0A01` | On Air sign | `On air/OnAir.X` |
| `0x0A02` | RF test | `RF test` |
| `0x0A03` | On Air switch | `Switch E07` |
| `0x0A04` | Library sample | `MQTT bridge/PIC/Sample.X` |
| `0x0A05` | Distance sensor 1 (`sensors/distance-1`) | `Distance sensor/DistanceSensor.X` |
| `0x0A06` | Temperature/humidity sensor 1 (`sensors/temp-1`, `sensors/humidity-1`, `sensors/battery-1`) | `Temperature/TemperatureSensor.X` |

## Rules
- Take the next free number, add a row, and update "Next free". Set the ID as `RF_CLIENT_ID` in the project's `rfclient_config.h`.
- **The ID belongs to the unit, not the project.** Two units running the same firmware need an ID each (and usually a topic each).
- Don't reuse an ID until its old unit is out of service.
- 0x0000 and 0xFFFF are reserved.

## Why IDs must be unique
- The bridge stores topics by client ID and index. If two clients share an ID, each one's HELLO wipes the other's topics, and a message can be published on the other client's topic, with a normal ACK and no error.
- The ID forms the MQTT client ID (e.g. `rf-0a05`), and [MQTT-3.1.4-2] makes the broker disconnect an existing client when another connects with the same ID.

## Why a list (decided 2026-12-29)
Numbers handed out in sequence are unique by construction. The alternatives:
- **Build time:** changes with every rebuild, so the bridge and broker would see a new client each time.
- **Random 16-bit:** about a 0.07 % chance of a clash with 10 clients and 0.3 % with 20. Ruling one out needs a list anyway.
- **The PIC16F15225's Microchip Unique Identifier** (9 words at 8100h–8108h in the DIA, datasheet table 9-3): too long to send, and hashed to 16 bits it has the same odds as a random number. It would let one hex file go on several boards, but the ID isn't known until the unit runs, and it changes if the board is replaced.
- The CC1101 has no serial number (PARTNUM/VERSION are the same on every chip).

For a batch of identical units, MPLAB IPE's SQTP serialisation could write an incrementing ID to each one without rebuilding.
