# rfclient – PIC client library for the MQTT bridge

Client side of the 433 MHz radio protocol ([`radio-protocol.md`](../radio-protocol.md)) for PIC with XC8.

**Version 2 is non-blocking and event-driven, and publishes only so far.** Subscribing comes next. Until then, clients that subscribe (the On Air sign) need the previous version, kept in `v1.3/`. The API is not compatible with 1.x. `Sample.X` is the example project.

## Rules
- **Projects compile these files in place and never edit them.** The files are read-only. Library changes are made here deliberately, and every client picks them up when it's rebuilt.
- **The application API (`lib/rfclient.h`, `rfclient_config.h` settings, board functions) stays stable.** Protocol changes are made inside the library, so clients only need rebuilding. If the API ever has to change, bump the major version in `RFCLIENT_VERSION`.
- To edit a file here, make it writable first (`chmod u+w file`), then make it read-only again afterwards (`chmod a-w file`).

## Layout
| Path | Contents |
|---|---|
| `lib/rfclient.h/.c` | Application API and the protocol state machine |
| `lib/rflink.h/.c` | CC1101 link: wake-on-radio, polled receive, transmit with CCA |
| `lib/cc1101.h/.c` | SPI (MSSP1) and CC1101 register access and configuration |
| `lib/rflog.h/.c` | Optional serial log for the application, buffered on EUSART1 TX; `RF_LOG = 0` removes it |
| `lib/liblog.h` | The library's own messages, sent to the application's callback; internal |
| `lib/rf_proto.h` | Protocol constants (same names as `ESP32/src/rf_proto.h`); internal |
| `lib/rfclient_cfg.h` | Pulls in the project's `rfclient_config.h` and supplies defaults |
| `boards/advent_rx/` | Advent lights receiver PCB: config bits, pins, `board_init()`, optional solder-joint self-test |
| `template/rfclient_config.h` | Every setting, to copy into a new project |
| `Sample.X/` | Sample MPLAB X project: publishes a counter every 2 s |
| `v1.3/` | The last blocking version, with subscribing. To use it, change a project's source paths and include directories from `PIC/...` to `PIC/v1.3/...` |

## Using it in an MPLAB X project
1. Copy `template/rfclient_config.h` into the project folder and set `RF_CLIENT_ID`. Each client needs a unique ID: take the next free one from [`client-ids.md`](../client-ids.md) and add the client to the list there.
2. Add the source files by relative path, e.g. from `Documents/<name>/<name>.X`:
   - `../../MQTT bridge/PIC/lib/rfclient.c`, `rflink.c`, `cc1101.c`, `rflog.c`
   - `../../MQTT bridge/PIC/boards/advent_rx/board.c`, `selftest.c`
3. Project Properties → XC8 Compiler → Include directories:
   `../../MQTT bridge/PIC/lib`, `../../MQTT bridge/PIC/boards/advent_rx`, `.`
   The `.` entry is needed so that the library finds the project's `rfclient_config.h`.
4. In the application, write an ISR, an event handler and a main loop:

```c
#include "board.h"
#include "selftest.h"
#include "rflog.h"
#include "rfclient.h"

static void on_event(const client_event_t *ev) {
    if (ev->type == CLIENT_EV_PUBLISH_FAILED) {
        // ev->id is what client_publish() returned; ev->reason says why
    }
}

void __interrupt() isr(void) {
    client_isr();                   // Always first
    // The application's own interrupts
}

void main(void) {
    board_init();
    selftest_run();                 // Does nothing unless BOARD_SELFTEST = 1
    client_start(on_event);
    ei();
    while (1) {
        client_run();
        log_service();
        // The application's own work, e.g. client_publish()
        di();
        if (client_can_sleep() && !log_busy()) {
            SLEEP();
            NOP();
        }
        ei();
    }
}
```

**ISR rules**
- Every application needs an ISR that calls `client_isr()` first (from version 2.1). It only clears the library's interrupt flags and notes the events, for `client_run()` to deal with. Without it, or without `ei()`, a publish never completes.
- Keep the ISR short, as with any ISR. From version 2.3 the library has no strict timing of its own.
- The ISR must clear the application's own flags. Share data with the main loop through `volatile` variables.

**Main loop rules**
- Call `client_run()` after every wake, whatever caused it, and on every pass while awake.
- Sleep only if `client_can_sleep()` returns 1, and make that check, and the application's own, between `di()` and `SLEEP`. An enabled interrupt still ends Sleep with GIE off, or stops it from starting, and the ISR runs at `ei()`. With GIE on, an event between the check and `SLEEP` would be slept through.
- The application's own wake sources need their interrupt enabled, plus `PEIE` for those in `PIE1` and `PIE2`.
- Events are delivered from `client_run()`, never from an ISR or from inside `client_publish()`.

## Publishing
```c
uint8_t id = client_publish("switch/onair", (const uint8_t *)"1", 1, CLIENT_PUB_RETAIN);
```
- It returns at once. A non-zero id gets exactly one `CLIENT_EV_PUBLISH_OK` or `CLIENT_EV_PUBLISH_FAILED` event later. Applications that don't mind losing a message can ignore both.
- It returns 0 if the request was not accepted, usually because the previous one is still in progress. There is no event for that. One request is handled at a time.
- Every event also has the link quality: `ev->rssi`, the strength of the bridge's ACK in dBm (0 if there was none), and `ev->tries`, how many times the last message was tried. More than one try is an early sign of a weak link.
- `CLIENT_EV_PUBLISH_OK` means the bridge has accepted the message, not yet the broker.
- `CLIENT_FAIL_NO_ACK` means not confirmed: the message may have arrived with only the ACK lost. If it matters, publish the current state again later.
- Payload and topic: up to 56 bytes each. The payload is copied. The topic string must stay valid, and topics are recognised by address, so use the same constant each time.
- The bridge is sent each topic once per registration, for up to `RF_PUB_TOPICS` topics (default 4).

## Logging
The library writes to no UART, and its log messages are left out of the build by default. To turn them on for debugging:

```c
#define RF_LOG_LIBRARY  1       // In rfclient_config.h (about 1000 words of flash)
```
```c
board_init();
client_set_log(log_puts);       // Before client_start(), to include the startup messages
client_start(on_event);
```

- **`client_set_log(fn)`**: `fn(const char *text)` gets the messages in pieces. It should buffer rather than wait for the UART. `client_set_log(0)` turns the messages off again.
- **`rflog.h`** is an optional serial log for the application: `log_puts()`, `log_putdec()` etc., buffered on EUSART1 TX. The main loop sends the buffer: call `log_service()` on every pass, and do not sleep while `log_busy()`, because Sleep stops the UART. The library does not use it. `RF_LOG = 0` leaves it out. `selftest_run()` logs through it, if built.
- With `RF_LOG_LIBRARY = 0` (the default), `client_set_log()` has no effect. With `RF_LOG_LIBRARY = 1`, `RF_LOG_OTHER_FRAMES = 1` adds frames meant for other clients.

## Self-test
The solder-joint self-test takes about 1650 words of flash, so it is left out by default. To check a newly soldered board, set `BOARD_SELFTEST` to 1 in the project's `rfclient_config.h`. It logs the reset cause and PASS or FAIL. Otherwise `selftest_run()` does nothing and returns 0, so the call can stay in the application.

## Clock speed
**The PIC must run at 4 MHz.** `board_init()` sets this, so expect it to change the clock, and don't change it afterwards. The software delays, SPI clock and log baud rate all depend on it. Timer0's waits don't, as they run from LFINTOSC.

To use another speed, change these together in the board's files: `OSCFRQ` in `clock_init()`, `_XTAL_FREQ` and `LOG_SPBRG`. Only 4 MHz has been tested.
- Up to 16 MHz should need nothing else.
- At 32 MHz, SPI at FOSC/4 is 8 MHz, over the CC1101's 6.5 MHz limit for bursts without gaps, so also change `spi_init()` to FOSC/16. The PIC needs at least 2.5 V above 16 MHz.
- Below 4 MHz is untested. Everything the library does while awake would take longer.

## Resources the library uses
- The CC1101 on MSSP1, plus the board's CSn, SO and GDO2 pins
- Timer0, clocked from LFINTOSC so that it runs in Sleep (ACK timeout and retry back-off, and later the keep-alive for subscribers, which only has to run while nothing else does). Timer1 and Timer2 are free, so CCP and PWM are too. PWM stops in Sleep.
- GDO2 interrupt-on-change, `PIE0.IOCIE` and `PIE0.TMR0IE`. `client_isr()` handles both.
- No UART. The `rflog` helper uses EUSART1 TX when `RF_LOG = 1`.
- RAM: about 256 bytes for the `rflog` ring (with `RF_LOG = 1`), 64 for the RX buffer, 61 for the TX frame and 56 for the payload copy

## Behaviour
- A request sends HELLO if the client is not registered, then TOPIC if the bridge does not have the topic, then PUB. After `UNKNOWN_CLIENT` or `UNKNOWN_IDX` (e.g. the bridge rebooted) it starts again from HELLO, once.
- Each message is tried `RF_UPLINK_ATTEMPTS` times, with a random back-off between tries, if there is no ACK, the channel is busy or the bridge answers `BUSY`. The library then gives up on the request. `REJECTED` is not retried.
- The radio is asleep between requests and during back-off, and receives only while waiting for an ACK. HELLO sends `wake_ms` = 0, so the bridge never tries to wake the client.
- While the radio transmits, the PIC waits for its interrupt and leaves the SPI bus alone (from version 2.3), so that a nearby antenna is less likely to upset it. Keep the antenna away from the board and wiring all the same.
- The radio's configuration is checked, and the radio recalibrated, at the start of each request.
- LFINTOSC varies from 26.5 to 36 kHz, so the ACK wait and back-off settings are minimums. The real times are up to 36 % longer.
- The uplink sequence number increments for every new message, HELLO included. The bridge must process every HELLO regardless of its sequence number.
- The board's watchdog (advent_rx: WDTE = NSLEEP, 8 s) only runs while the PIC is awake. `client_run()` and `SLEEP` clear it.

## Not yet in the library
- Subscribing (SUB, PING, receiving messages) in the version 2 API; UNSUB.
- Other boards. Each needs a `board.h` with the items listed at the top of `boards/advent_rx/board.h`, and a `board.c` with the configuration bits and `board_init()`. If only one project uses the board, keep both files in that project's folder and leave `boards/advent_rx` out of its sources and include directories (e.g. `Distance sensor/DistanceSensor.X`). If several will, add a `boards/<name>/` folder here.
