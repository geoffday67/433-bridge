# rfclient – PIC client library for the MQTT bridge

Client side of the 433 MHz radio protocol (`radio-protocol.md`) for PIC with XC8. It subscribes (HELLO, SUB, PING, and receiving downlink PUBs) and, from version 1.1, publishes (TOPIC and uplink PUB). It was taken from the On Air test client (`On air/OnAir.X`), which is also the example project for subscribing. `Switch E07/OnAirSwitch.X` is the example for publishing.

## Rules
- **Projects compile these files in place and never edit them.** The files are read-only. Library changes are made here deliberately, and every client picks them up when it's rebuilt.
- **The application API (`lib/rfclient.h`, `rfclient_config.h` settings, board functions) stays stable.** Protocol changes are made inside the library, so clients only need rebuilding. If the API ever has to change, bump the major version in `RFCLIENT_VERSION`.
- To edit a file here, make it writable first (`chmod u+w file`), then make it read-only again afterwards (`chmod a-w file`).

## Layout
| Path | Contents |
|---|---|
| `lib/rfclient.h/.c` | Application API, protocol exchanges, sleep/wake loop |
| `lib/rflink.h/.c` | CC1101 link: wake-on-radio, receive with timeout, transmit with CCA |
| `lib/cc1101.h/.c` | SPI (MSSP1) and CC1101 register access and configuration |
| `lib/rflog.h/.c` | Optional serial log for the application, buffered on EUSART1 TX; `RF_LOG = 0` removes it |
| `lib/liblog.h` | The library's own messages, sent to the application's callback; internal |
| `lib/rf_proto.h` | Protocol constants (same names as `ESP32/src/rf_proto.h`); internal |
| `lib/rfclient_cfg.h` | Pulls in the project's `rfclient_config.h` and supplies defaults |
| `boards/advent_rx/` | Advent lights receiver PCB: config bits, pins, `board_init()`, solder-joint self-test |
| `template/rfclient_config.h` | Every setting, to copy into a new project |

## Using it in an MPLAB X project
1. Copy `template/rfclient_config.h` into the project folder and set `RF_CLIENT_ID`. Each client needs a unique ID, and 0x0000 and 0xFFFF are reserved.
2. Add the source files by relative path, e.g. from `Documents/<name>/<name>.X`:
   - `../../MQTT bridge/PIC/lib/rfclient.c`, `rflink.c`, `cc1101.c`, `rflog.c`
   - `../../MQTT bridge/PIC/boards/advent_rx/board.c`, `selftest.c`
3. Project Properties → XC8 Compiler → Include directories:
   `../../MQTT bridge/PIC/lib`, `../../MQTT bridge/PIC/boards/advent_rx`, `.`
   The `.` entry is needed so that the library finds the project's `rfclient_config.h`.
4. In the application, define `client_subs[]`, `client_nsubs` and `client_on_message()`:

```c
#include "board.h"
#include "selftest.h"
#include "rfclient.h"

const char *const client_subs[] = { "onair/set" };
const uint8_t client_nsubs = sizeof client_subs / sizeof client_subs[0];

void client_on_message(uint8_t idx, const uint8_t *payload, uint8_t len, uint8_t flags) {
    // idx = position in client_subs; flags: CLIENT_MSG_RETAINED, CLIENT_MSG_TRUNC
}

void main(void) {
    board_init();
    selftest_run();                 // Optional
    client_start();
    while (1) {
        client_poll();              // Sleeps until something happens and handles it
    }
}
```

`client_poll()` returns `CLIENT_EV_RADIO` and/or `CLIENT_EV_TICK`. It returns 0 if another wake source the application has enabled woke the PIC, so the application can do its own work there.

## Publishing
```c
if (client_publish("switch/onair", (const uint8_t *)"1", 1, CLIENT_PUB_RETAIN)) {
    // The bridge has accepted it (not yet the broker)
}
```
- It returns 0 if there was no ACK, or the bridge was busy or refused it. The message may still have arrived with only the ACK lost, so publish the current state again later. The library does not retry beyond `RF_UPLINK_ATTEMPTS`.
- Payload and topic: up to 56 bytes each. The topic string must stay valid after the call, and topics are recognised by address, so use the same constant each time.
- The bridge is sent each topic once per registration, for up to `RF_PUB_TOPICS` topics (default 4).
- Do not call it from `client_on_message()`. Set a flag there and publish after `client_poll()` returns.

**Publish and subscribe:** call `client_publish()` between calls to `client_poll()`.

**Publish only:** set `RF_WAKE_MS` to 0 and `client_nsubs` to 0, and use `client_sleep(seconds)` instead of `client_poll()`. The CC1101 is then in SLEEP between publishes and nothing is received. `client_sleep(0)` uses no timer, so only the application's own wake source ends it. Such a client still has to define `client_subs[]` (`{ 0 }`) and an empty `client_on_message()`.

## Logging
The library writes to no UART and logs nothing by default. The application turns its messages on by passing a callback:

```c
board_init();
client_set_log(log_puts);       // Before client_start(), to include the startup messages
client_start();
```

- **`client_set_log(fn)`**: `fn(const char *text)` gets the messages in pieces. It must buffer rather than wait for the UART, because it is called during radio exchanges. `client_set_log(0)` turns the messages off again.
- **`client_set_idle(fn)`**: `fn(before_sleep)` is called while the library waits, so the application can send buffered output, and with `before_sleep` = 1 just before Sleep, when it must finish sending. The advent_rx `board_init()` sets it to `log_idle` when `RF_LOG = 1`. An application with its own serial code sets `RF_LOG` to 0 and passes its own function after `board_init()`.
- **`rflog.h`** is an optional serial log for the application: `log_puts()`, `log_putdec()` etc., buffered on EUSART1 TX. The library does not use it. `RF_LOG = 0` leaves it out. `selftest_run()` logs through it.
- `RF_LOG_LIBRARY = 0` leaves the library's messages out of the build to save flash; `client_set_log()` then has no effect. `RF_LOG_OTHER_FRAMES = 1` adds frames meant for other clients.

## Resources the library uses
- The CC1101 on MSSP1, plus the board's CSn, SO and GDO2 pins
- Timer0, clocked from LFINTOSC in asynchronous mode, so it keeps running in Sleep (the keep-alive period, or the `client_sleep()` time)
- GDO2 interrupt-on-change, `PIE0.IOCIE` and `PIE0.TMR0IE`. GIE stays clear: interrupts only wake the PIC from Sleep, and there is no ISR.
- No UART. The `rflog` helper uses EUSART1 TX when `RF_LOG = 1`.
- RAM: about 256 bytes for the `rflog` ring (with `RF_LOG = 1`), 64 for the RX buffer and 61 for the TX frame

## Behaviour
- At startup and after any `UNKNOWN_CLIENT` / `UNKNOWN_IDX` reply: HELLO (`wake_ms` = `RF_WAKE_MS`), then SUB for each filter. A failed registration is retried every keep-alive period.
- Between exchanges: the PIC is in Sleep and the CC1101 in wake-on-radio, polling every 250 ms (MCSM2 = 0x0D; measured 86 µA average on the Advent lights trees).
- Every `RF_PING_INTERVAL_S`: check that the CC1101 still holds its configuration (reconfigure if not), recalibrate it, then PING the bridge.
- Downlink PUBs are ACKed before `client_on_message()` runs. A repeated sequence number is re-ACKed and not delivered again.
- The uplink sequence number increments for every new message, HELLO included. The bridge must process every HELLO regardless of its sequence number.
- The board's watchdog (advent_rx: WDTE = NSLEEP, 8 s) only runs while the PIC is awake. The library clears it in its loops.

## Not yet in the library
- UNSUB.
- Other boards: add a `boards/<name>/` folder providing the `board.h` items listed at its top, plus `board_init()`.
