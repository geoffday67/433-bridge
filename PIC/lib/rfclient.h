/*
 * rfclient.h - MQTT bridge radio client library for PIC (XC8), application API.
 *
 * Version 2 is non-blocking: requests return at once, and their results arrive later as
 * events. It publishes only so far; subscribing is still to come (it is in v1.3).
 *
 * How it works:
 *   - The application must have an ISR, and it must call client_isr() first. That only notes
 *     that something has happened. Interrupts have to be on: ei() after client_start().
 *   - The application calls client_run() from its main loop, at least after every wake
 *     from Sleep, whatever caused it. That moves the library on and calls the event
 *     handler, so handlers run in the main loop, not in the ISR.
 *   - The application puts the PIC to sleep, and only when client_can_sleep() allows it.
 *     The checks and SLEEP must be done with interrupts off (di() / ei()). An interrupt
 *     still ends Sleep, or stops it from starting, and the ISR then runs at ei(). With
 *     interrupts on, an event between the check and SLEEP would be slept through.
 *
 * Typical application:
 *     void __interrupt() isr(void) {
 *         client_isr();
 *         // The application's own interrupts
 *     }
 *
 *     void main(void) {
 *         board_init();
 *         client_start(on_event);
 *         ei();
 *         while (1) {
 *             client_run();
 *             // The application's own work, e.g. client_publish()
 *             di();
 *             if (client_can_sleep()) {    // and the application has nothing left to do
 *                 SLEEP();
 *                 NOP();
 *             }
 *             ei();
 *         }
 *     }
 *
 * Keep the ISR short, ideally under 100 us. A long one while a frame is being sent can make
 * the library miss that it started, and report the channel as busy.
 *
 * The PIC must run at 4 MHz. board_init() sets this; do not change the clock afterwards.
 *
 * The library uses, and the application must leave alone:
 *   - the CC1101 on MSSP1 and the board's radio pins (board.h)
 *   - Timer0 (ACK timeout and retry back-off, and later the keep-alive for subscribers;
 *     runs in Sleep from LFINTOSC). Timer1 and Timer2 are free.
 *   - the GDO2 interrupt-on-change, PIE0.IOCIE and PIE0.TMR0IE
 * It does not touch a UART: logging goes through client_set_log().
 */
#ifndef RFCLIENT_H
#define RFCLIENT_H

#include <stdint.h>

#define RFCLIENT_VERSION        "2.2"

// ---------------------------------------------------------------------------
// Events
// ---------------------------------------------------------------------------

typedef enum {
    CLIENT_EV_REGISTERED,       // The bridge has accepted this client. Sent again if the bridge
                                // forgets it (e.g. reboots) and the library registers again
    CLIENT_EV_PUBLISH_OK,       // The bridge has accepted message 'id' (not yet the broker)
    CLIENT_EV_PUBLISH_FAILED    // Message 'id' was given up on: see 'reason'
} client_event_type_t;

typedef enum {
    CLIENT_FAIL_NONE,           // Not a failure
    CLIENT_FAIL_NO_ACK,         // No ACK after every attempt, or the channel was never clear.
                                // The message may have arrived with only the ACK lost
    CLIENT_FAIL_BUSY,           // The bridge was still too busy to take it on the last attempt,
                                // e.g. because it cannot reach the broker
    CLIENT_FAIL_REJECTED        // The bridge refused it, or would not register this client
} client_fail_t;

typedef struct {
    client_event_type_t type;
    uint8_t             id;     // From client_publish(); 0 for CLIENT_EV_REGISTERED
    client_fail_t       reason; // CLIENT_EV_PUBLISH_FAILED only
    // Link quality, for diagnosis:
    int16_t             rssi;   // Strength of the bridge's ACK here, in dBm; 0 if there was none
    uint8_t             tries;  // Times the last message was tried, 1 to RF_UPLINK_ATTEMPTS
} client_event_t;

// Called from client_run(), so it may take its time within reason and may call
// client_publish(). It must not call client_run(). 'ev' is valid only during the call.
typedef void (*client_handler_t)(const client_event_t *ev);

// ---------------------------------------------------------------------------
// Running
// ---------------------------------------------------------------------------

// Set up the radio, timer and wake sources. Call after board_init() (and after
// selftest_run(), which resets the radio), then turn interrupts on with ei(). 'handler' may
// be 0 to ignore all events.
void client_start(client_handler_t handler);

// Call first in the application's ISR, on every interrupt. Takes a few us. Without it nothing
// is ever received or timed out, and a publish never completes.
void client_isr(void);

// Do whatever is due, one step per call, and return. Blocks only while a frame is being
// sent (a few ms). Clears the watchdog.
void client_run(void);

// 1 if the library has nothing to do until one of its interrupts. If 0, call client_run()
// again rather than sleep. Call it with interrupts off, just before SLEEP.
uint8_t client_can_sleep(void);

// ---------------------------------------------------------------------------
// Publishing
// ---------------------------------------------------------------------------

// client_publish() flags
#define CLIENT_PUB_RETAIN       0x01    // The broker keeps the message as retained

// Ask for 'len' bytes (up to 56) to be published on 'topic' (1 to 56 characters, no
// wildcards). Returns at once with an id (1..255), or 0 if the request was not accepted:
// the previous one is still in progress, a length is out of range, or client_start() has
// not been called. Every id returned gets exactly one CLIENT_EV_PUBLISH_OK or
// CLIENT_EV_PUBLISH_FAILED event, after this call has returned.
//
// The payload is copied. 'topic' is not: it must stay valid and unchanged, and topics are
// recognised by address, so pass the same constant each time. The library registers with
// the bridge and declares the topic first when needed. The bridge is sent each topic once
// per registration, up to RF_PUB_TOPICS of them; beyond that they take turns.
uint8_t client_publish(const char *topic, const uint8_t *payload, uint8_t len, uint8_t flags);

// ---------------------------------------------------------------------------
// Logging, for debugging. The library's messages are left out unless rfclient_config.h sets
// RF_LOG_LIBRARY to 1. They then go to the function given to client_set_log(), and nowhere
// until it is called.
// ---------------------------------------------------------------------------

// Receives the library's messages as zero-terminated pieces of text, not whole lines; lines
// end with "\r\n". 'text' is valid only during the call. Buffer it rather than wait for the
// UART, and do not call the library from it.
typedef void (*client_log_fn)(const char *text);

// Send the library's messages to 'log'; 0 turns them off again (the default). Call it before
// client_start() to see the startup messages too. Does nothing unless
// RF_LOG_LIBRARY = 1.
void client_set_log(client_log_fn log);

#endif
