/*
 * main.c - rfclient sample: publishes to "bridge/sample/publish" every 2 seconds.
 * Subscribing will be added when the library supports it again.
 *
 * The payload is "count,rssi,tries", e.g. "142,-78,1". rssi (dBm) and tries describe the
 * PREVIOUS publish, as a message cannot carry the result of its own. "143,0,3" means the
 * previous one had no ACK after 3 tries. The first message is "0,0,0". With this the link can
 * be checked on battery power, with no serial lead to upset the antenna.
 *
 * Runs on the Advent lights receiver PCB (PIC16F15225 + Ebyte E07 / CC1101). Log on TP1
 * (RC1) at 38400 8N1. To see the messages on another machine:
 *
 *   mosquitto_sub -h <broker> -t bridge/sample/publish
 */

#include "board.h"
#include "selftest.h"
#include "rflog.h"
#include "rfclient.h"

// ---------------------------------------------------------------------------
// Events from the library, called from client_run()
// ---------------------------------------------------------------------------

// Result of the previous publish, sent with the next one
static int16_t last_rssi; // dBm; 0 = no ACK
static uint8_t last_tries;

static void on_event(const client_event_t *ev) {
    if (ev->type != CLIENT_EV_REGISTERED) {
        last_rssi = ev->rssi;
        last_tries = ev->tries;
    }

    switch (ev->type) {
        case CLIENT_EV_REGISTERED:
            log_puts("Registered with the bridge\r\n");
            break;

        case CLIENT_EV_PUBLISH_OK: // Nothing to do: the bridge has it
            log_puts("ok\r\n");
            break;

        case CLIENT_EV_PUBLISH_FAILED:
            // This sample just carries on with the next value, so a lost message shows up as a
            // gap in the count.
            log_puts("failed");
            log_puts(ev->reason == CLIENT_FAIL_NO_ACK ? ": no ACK\r\n" :
                    ev->reason == CLIENT_FAIL_BUSY ? ": bridge busy\r\n" : ": rejected\r\n");
            break;
    }
}

// ---------------------------------------------------------------------------
// Publishing
// ---------------------------------------------------------------------------

// The library recognises a topic by its address, so always pass the same constant.
static const char pub_topic[] = "bridge/sample/publish";

// Write 'value' in decimal at 'p', without a terminator. Returns the number of characters.
static uint8_t put_uint(char *p, uint16_t value) {
    uint8_t len = 0;
    uint16_t div = 10000;

    while (div > 1 && value < div) { // Skip leading zeros
        div /= 10;
    }
    while (div) {
        p[len++] = (char) ('0' + value / div % 10);
        div /= 10;
    }
    return len;
}

static void publish_counter(uint16_t value) {
    char text[16]; // At most "65535,-138,3"; payloads need no terminator
    uint8_t len = put_uint(text, value);

    text[len++] = ',';
    if (last_rssi < 0) {
        text[len++] = '-';
    }
    len += put_uint(text + len, (uint16_t) (last_rssi < 0 ? -last_rssi : last_rssi));
    text[len++] = ',';
    len += put_uint(text + len, last_tries);

    // Returns at once; the result comes to on_event() with this id.
    uint8_t id = client_publish(pub_topic, (const uint8_t *) text, len, 0);

    log_puts("Publish ");
    for (uint8_t i = 0; i < len; i++) {
        log_putc(text[i]);
    }
    if (id) {
        log_puts(", id ");
        log_putdec(id);
        log_puts(" ... ");
        // log_puts("\r\n");
    } else {
        log_puts(" skipped: the previous one is still in progress\r\n");
    }
}

// ---------------------------------------------------------------------------
// 2 second timer
// ---------------------------------------------------------------------------

// The library uses Timer0; Timer1 and Timer2 are free. Timer1 has to run in Sleep,
// and its interrupt has to be enabled to wake the PIC.
//
// LFINTOSC, 31 kHz nominal (26.5 to 36 kHz): 62000 counts = 2.0 s nominal (1.7 to 2.3 s).
#define T1_START    ((uint16_t)(65536UL - 62000UL))

static volatile uint8_t tick; // Set by the ISR every 2 seconds

static void publish_timer_start(void) {
    T1CON = 0; // Off while loading
    TMR1H = (uint8_t) (T1_START >> 8);
    TMR1L = (uint8_t) (T1_START & 0xFF);
    PIR1bits.TMR1IF = 0;
    T1CON = 0b00000101; // CKPS = 00 (1:1), SYNC = 1 (asynchronous), ON = 1
}

static void publish_timer_init(void) {
    T1CON = 0;
    T1GCON = 0; // No gate
    T1CLK = 0x04; // CS = 00100: LFINTOSC
    PIE1bits.TMR1IE = 1;
    INTCONbits.PEIE = 1; // Needed for PIE1 interrupts to wake the PIC
    publish_timer_start();
}

// ---------------------------------------------------------------------------
// Interrupts
// ---------------------------------------------------------------------------

void __interrupt() isr(void) {
    client_isr(); // Required, and always first

    if (PIR1bits.TMR1IF) {
        PIR1bits.TMR1IF = 0;
        tick = 1;
    }
}

// ---------------------------------------------------------------------------

void main(void) {
    uint16_t counter = 0;

    board_init();
    log_puts("\r\nrfclient sample\r\n");
    selftest_run(); // Optional
    // client_set_log(log_puts); // Logs the library's radio exchanges. Also needs RF_LOG_LIBRARY = 1
    client_start(on_event);
    publish_timer_init();
    ei();

    while (1) {
        client_run(); // Moves the library on; calls on_event()
        log_service(); // Sends the next character of the log

        if (tick) {
            tick = 0;
            publish_timer_start(); // Reload for the next 2 seconds
            publish_counter(counter++);
        }

        // Interrupts are off from the checks to SLEEP, so no event can slip in between. An
        // interrupt still ends SLEEP, or stops it from starting, and the ISR runs at ei().
        // The log has to finish first, because Sleep stops the UART.
        di();
        if (client_can_sleep() && !tick && !log_busy()) {
            SLEEP();
            NOP();
        }
        ei();
    }
}
