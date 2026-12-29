/*
 * rfclient.h - MQTT bridge radio client library for PIC (XC8), application API.
 *
 * This API is meant to stay stable: protocol changes are made inside the library,
 * so client projects only need rebuilding. Nothing here depends on the protocol's
 * wire values (rf_proto.h is internal).
 *
 * The library uses, and the application must leave alone:
 *   - the CC1101 on MSSP1 and the board's radio pins (board.h)
 *   - Timer0 (keep-alive timer, runs in Sleep from LFINTOSC)
 *   - the GDO2 interrupt-on-change and PIE0.IOCIE / PIE0.TMR0IE
 * It does not touch a UART: logging goes through client_set_log().
 * GIE stays clear: interrupts are only used to wake from Sleep, with no ISR.
 *
 * The application provides:
 *   const char *const client_subs[];   subscription filters, index = position
 *   const uint8_t client_nsubs;
 *   void client_on_message(uint8_t idx, const uint8_t *payload, uint8_t len, uint8_t flags);
 *       Called once per new message on subscription 'idx', after the ACK has gone.
 *       Duplicates are only re-ACKed. 'flags': CLIENT_MSG_*. The payload pointer is
 *       valid only during the call.
 *
 * Typical main():
 *     board_init();
 *     client_start();
 *     while (1) {
 *         client_poll();               // Sleeps until something happens, handles it
 *     }
 *
 * Publish-only clients (added in 1.1) set client_nsubs = 0 and RF_WAKE_MS = 0, and
 * loop on client_publish() and client_sleep() instead of client_poll(). The radio is
 * then fully asleep between publishes, and nothing is received.
 */
#ifndef RFCLIENT_H
#define RFCLIENT_H

#include <stdint.h>

#define RFCLIENT_VERSION        "1.3"

// client_on_message() flags
#define CLIENT_MSG_RETAINED     0x01    // The broker delivered a retained message
#define CLIENT_MSG_TRUNC        0x02    // Payload was truncated by the bridge (over 56 bytes)

// client_publish() flags
#define CLIENT_PUB_RETAIN       0x01    // The broker keeps the message as retained

// client_poll() / client_sleep() result bits: what woke the PIC
#define CLIENT_EV_RADIO         0x01    // A packet (handled; messages went to client_on_message)
#define CLIENT_EV_TICK          0x02    // The keep-alive period (PING, radio check)

// Provided by the application
extern const char *const client_subs[];
extern const uint8_t client_nsubs;
void client_on_message(uint8_t idx, const uint8_t *payload, uint8_t len, uint8_t flags);

extern uint8_t client_registered;   // 1 once HELLO and every SUB have been ACKed OK

// ---------------------------------------------------------------------------
// Logging (optional). The library is silent until client_set_log() is called, and leaves
// all output to the application.
// ---------------------------------------------------------------------------

// Receives the library's messages as zero-terminated pieces of text, not whole lines; lines
// end with "\r\n". 'text' is valid only during the call. It is called in the middle of
// radio exchanges, where replies are due within about 10 ms, so buffer the text rather than
// wait for the UART. Do not call the library from it.
typedef void (*client_log_fn)(const char *text);

// Send the library's messages to 'log'; 0 turns them off again (the default). Call it before
// client_start() to see the startup messages too. Needs RF_LOG_LIBRARY = 1 (the default).
void client_set_log(client_log_fn log);

// Gives the application time to send buffered output while the library is waiting:
//   before_sleep = 0   called often in wait loops. Return at once (tens of us).
//   before_sleep = 1   called just before SLEEP, which stops the UART's clock. Return once
//                      everything has been sent, or characters are lost or garbled.
// This matters for the application's own output as well as the library's.
typedef void (*client_idle_fn)(uint8_t before_sleep);

// Set the idle callback; 0 = none (the default). The advent_rx board_init() sets it to
// rflog's log_idle() when RF_LOG = 1, so only applications with their own serial code
// need to call this (after board_init()).
void client_set_idle(client_idle_fn idle);

// ---------------------------------------------------------------------------

void    client_start(void);         // Radio, keep-alive timer, wake sources; registers on the first client_poll()
uint8_t client_poll(void);          // Sleep until a packet, the keep-alive period or another enabled wake source; returns CLIENT_EV_*
uint8_t client_register(void);      // HELLO then SUB x n; returns 1 on success (client_poll() does this itself)
uint8_t client_ping(void);          // Keep-alive and poll for queued messages; returns 1 if ACKed OK

// Publish 'len' bytes (up to 56) on 'topic' (up to 56 characters, no wildcards). Registers
// first if needed, and again if the bridge has forgotten us. Returns 1 once the bridge has
// accepted the message, 0 if it did not: it may still have arrived with only the ACK lost,
// so after a 0 publish the current state again. 'topic' must stay valid and unchanged
// after the call (a string literal is fine). The bridge is sent each topic once, up to
// RF_PUB_TOPICS of them; beyond that, topics take turns and are sent again as needed.
// Clients that also subscribe can mix this with client_poll(). Do not call it from
// client_on_message(): an exchange is still in progress there. Set a flag and publish
// after client_poll() returns.
uint8_t client_publish(const char *topic, const uint8_t *payload, uint8_t len, uint8_t flags);

// Radio to SLEEP (not listening), then PIC to Sleep until 'wake_s' seconds have passed
// (1..255, approximate; 0 = no timer) or another enabled wake source fires. If one is
// already pending it returns at once. Returns CLIENT_EV_TICK or 0. Uses Timer0 in place
// of the keep-alive, so do not mix with client_poll().
uint8_t client_sleep(uint8_t wake_s);

#endif
