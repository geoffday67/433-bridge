/*
 * rfclient.c - Client side of the MQTT bridge radio protocol, as a state machine.
 *
 * One publish request is handled at a time. It takes up to three messages, each sent only
 * if needed:
 *   HELLO   registers with the bridge
 *   TOPIC   gives the topic an idx, once per registration
 *   PUB     the message itself, using the idx
 * If the bridge answers UNKNOWN_CLIENT or UNKNOWN_IDX (e.g. it rebooted), the request
 * starts again from HELLO, once.
 *
 * States, moved on by client_run():
 *
 *   IDLE --client_publish()--> BEGIN --> SEND --> SENDING --sent--> WAIT_ACK --ACK--> SEND
 *                                         ^          |                 |     (next message)
 *                                         |          | busy            |     or IDLE + event
 *                                         |          v                 |
 *                                         +-timer- BACKOFF <-----------+
 *                                                         timeout, or bridge BUSY
 *                                         (IDLE + event after RF_UPLINK_ATTEMPTS)
 *
 * SENDING, WAIT_ACK and BACKOFF wait for an interrupt, so the application may sleep in them:
 *   GDO2 falling (IOC)   a packet has ended, ours or a received one, or been dropped by the
 *                        radio. The FIFOs say which; one edge can stand for several packets.
 *   Timer0               the time allowed for sending, the ACK timeout or the back-off has run
 *                        out.
 * The application's ISR calls client_isr(), which only clears the hardware flags and sets
 * link_event and timer_event. Everything else, SPI included, happens in client_run().
 *
 * Sequence numbers: the uplink seq increments for every new message (retries keep it),
 * including across HELLO, so a HELLO never repeats the seq of the message before it.
 *
 * Power: the CC1101 is in SLEEP in IDLE and BACKOFF, sending in SENDING (or receiving, if the
 * channel was busy) and receiving in WAIT_ACK.
 */

#include "board.h"
#include "rfclient_cfg.h"
#include "liblog.h"
#include "cc1101.h"
#include "rflink.h"
#include "rf_proto.h"
#include "rfclient.h"

#define ID_HI       ((uint8_t)(RF_CLIENT_ID >> 8))
#define ID_LO       ((uint8_t)(RF_CLIENT_ID & 0xFF))

// ---------------------------------------------------------------------------
// Timer0: LFINTOSC, 26.5 to 36 kHz (31 kHz nominal). Times are worked out for 36 kHz, so
// they are minimums: at 31 kHz they are 16 % longer. 16 bits last 1.8 s at 36 kHz.
// ---------------------------------------------------------------------------

#define COUNTS(ms)          ((uint16_t)((ms) * 36UL + 1UL))    // + 1: the first may be a part count

#define ACK_COUNTS          COUNTS(RF_ACK_WAIT_MS)
#define PACKET_COUNTS       COUNTS(5)   // A packet to be sent, or the rest of one that is arriving
                                        // (2.3 ms at most)
#define BACKOFF_MIN_COUNTS  COUNTS(RF_BACKOFF_MIN_MS)
#define BACKOFF_MAX_COUNTS  COUNTS(RF_BACKOFF_MAX_MS)

#if RF_ACK_WAIT_MS < 1 || RF_ACK_WAIT_MS > 1800
#error "RF_ACK_WAIT_MS out of range (1..1800)"
#endif
#if RF_BACKOFF_MIN_MS > RF_BACKOFF_MAX_MS || RF_BACKOFF_MAX_MS > 1800
#error "RF_BACKOFF_MIN_MS / RF_BACKOFF_MAX_MS out of range (min <= max <= 1800)"
#endif

typedef enum {
    ST_OFF,             // client_start() not called yet
    ST_IDLE,            // No request
    ST_BEGIN,           // New request: get the radio ready and choose the first message
    ST_SEND,            // The frame in tx is due to be sent
    ST_SENDING,         // Radio told to send it; Timer0 running. No SPI until it has finished
    ST_WAIT_ACK,        // Sent; radio in RX, Timer0 running
    ST_BACKOFF          // Waiting to send it again; radio asleep, Timer0 running
} state_t;

static state_t  state;
static volatile uint8_t timer_event;    // Set by client_isr() when Timer0 runs out
static client_handler_t handler;    // 0 = none
#if RF_LOG_LIBRARY
static client_log_fn    log_fn;     // 0 = the library's messages go nowhere
#endif

// The request
static uint8_t     req_id;
static const char *req_topic;
static uint8_t     req_payload[RF_MAX_STR];
static uint8_t     req_len;
static uint8_t     req_flags;
static uint8_t     req_restarted;   // 1: already started again after UNKNOWN_CLIENT / _IDX

// The message being sent for it
static uint8_t  tx[RF_MAX_FRAME];
static uint8_t  tx_len;
static uint8_t  tx_attempt;         // 1..RF_UPLINK_ATTEMPTS
static uint8_t  ack_extended;       // 1: the timeout was extended for a packet arriving
static uint8_t  up_seq;

// What the bridge holds for us
static uint8_t  registered;
static const char *pub_topics[RF_PUB_TOPICS];   // Topic for each idx; 0 = none
static uint8_t  pub_next;           // Next idx to reuse when all are taken

static uint16_t rng;

// 16-bit xorshift (7, 9, 8)
static uint16_t rand16(void) {
    rng ^= rng << 7;
    rng ^= rng >> 9;
    rng ^= rng << 8;
    return rng;
}

// ---------------------------------------------------------------------------
// Logging, to the application's callback
// ---------------------------------------------------------------------------

void client_set_log(client_log_fn log) {
#if RF_LOG_LIBRARY
    log_fn = log;
#else
    (void)log;
#endif
}

#if RF_LOG_LIBRARY
static const char *const type_names[] = {
    "HELLO", "TOPIC", "SUB", "UNSUB", "PUB", "PING", "ACK", "WAKE"
};

void lib_log_puts(const char *s) {
    if (log_fn) {
        log_fn(s);
    }
}

void lib_log_putc(char c) {
    char buf[2];
    buf[0] = c;
    buf[1] = 0;
    lib_log_puts(buf);
}

void lib_log_puthex(uint8_t v) {
    static const char hex[] = "0123456789ABCDEF";
    char buf[5];
    buf[0] = '0';
    buf[1] = 'x';
    buf[2] = hex[v >> 4];
    buf[3] = hex[v & 0x0F];
    buf[4] = 0;
    lib_log_puts(buf);
}

void lib_log_putdec(int16_t v) {
    char buf[7];                        // "-32768"
    uint8_t i = sizeof buf - 1;
    uint16_t u = v < 0 ? 0u - (uint16_t)v : (uint16_t)v;

    buf[i] = 0;
    do {
        buf[--i] = (char)('0' + u % 10);
        u /= 10;
    } while (u);
    if (v < 0) {
        buf[--i] = '-';
    }
    lib_log_puts(buf + i);
}

static void put_status(uint8_t st) {
    switch (st) {
    case RF_ST_OK:              lib_log_puts("OK"); break;
    case RF_ST_UNKNOWN_CLIENT:  lib_log_puts("UNKNOWN_CLIENT"); break;
    case RF_ST_UNKNOWN_IDX:     lib_log_puts("UNKNOWN_IDX"); break;
    case RF_ST_REJECTED:        lib_log_puts("REJECTED"); break;
    case RF_ST_BUSY:            lib_log_puts("BUSY"); break;
    default:                    lib_log_puts("status "); lib_log_puthex(st); break;
    }
}

// "UP <type> seq <n> try <n>: "
static void log_up(void) {
    lib_log_puts("UP ");
    lib_log_puts(type_names[tx[2] >> 4]);
    lib_log_puts(" seq ");
    lib_log_puthex(tx[3]);
    lib_log_puts(" try ");
    lib_log_putdec(tx_attempt);
    lib_log_puts(": ");
}

static void put_rssi(void) {
    lib_log_puts(" RSSI ");
    lib_log_putdec(link_rssi_dbm);
}
#else
#define put_status(st)  ((void)0)
#define log_up()        ((void)0)
#define put_rssi()      ((void)0)
#endif

#if RF_LOG_LIBRARY && RF_LOG_OTHER_FRAMES
static void log_other(uint8_t len) {
    const uint8_t *f = LINK_FRAME;
    lib_log_puts("RX other: ");
    if (len < RF_HDR_LEN) {
        lib_log_putdec(len);
        lib_log_puts(" bytes");
    } else {
        lib_log_puthex(f[0]);
        lib_log_puthex(f[1]);
        lib_log_puts((f[2] & RF_F_DN) ? " DN " : " UP ");
        lib_log_puts(type_names[f[2] >> 4 & 0x07]);
        lib_log_puts(" seq ");
        lib_log_puthex(f[3]);
    }
    put_rssi();
    lib_log_puts("\r\n");
}
#else
#define log_other(len)  ((void)0)
#endif

// ---------------------------------------------------------------------------
// Timer0, 16-bit: counts up from a value loaded while it is stopped, and sets TMR0IF when it
// rolls over; client_isr() turns that into timer_event. (8-bit mode has a period register,
// but a new period is only sure to take effect once the old one has run out, and the waits
// here differ a lot.)
// ---------------------------------------------------------------------------

#define T0_OFF      0b00010000          // EN = 0, MD16 = 1 (16-bit), OUTPS = 1:1
#define T0_ON       0b10010000          // EN = 1

static void timer_init(void) {
    T0CON0 = T0_OFF;
    T0CON1 = 0b10010000;                // CS = 100 LFINTOSC, ASYNC = 1 (runs in Sleep), CKPS = 1:1
    PIR0bits.TMR0IF = 0;
    timer_event = 0;
    PIE0bits.TMR0IE = 1;
}

static void timer_stop(void) {
    T0CON0 = T0_OFF;
    PIR0bits.TMR0IF = 0;                // Before timer_event, in case interrupts are off
    timer_event = 0;
}

// timer_event is set after 'counts' clocks. The timer then carries on, which does no harm: every
// use ends with timer_stop() or another timer_start().
static void timer_start(uint16_t counts) {
    uint16_t start = 0u - counts;
    timer_stop();
    TMR0H = (uint8_t)(start >> 8);      // Held in a buffer until TMR0L is written
    TMR0L = (uint8_t)(start & 0xFF);
    T0CON0 = T0_ON;
}

// ---------------------------------------------------------------------------
// Building messages
// ---------------------------------------------------------------------------

// Finish the frame in tx, whose body of 'blen' bytes is already at tx + 4.
static void finish_frame(uint8_t type, uint8_t flags, uint8_t blen) {
    tx[0] = ID_HI;
    tx[1] = ID_LO;
    tx[2] = (uint8_t)(type << 4 | flags);
    tx[3] = ++up_seq;
    tx_len = RF_HDR_LEN + blen;
}

// The idx for a publish topic: the one it already has, else a free one, else the next in
// turn. Topics are compared by address.
static uint8_t find_pub_idx(const char *topic) {
    uint8_t idx;
    for (idx = 0; idx < RF_PUB_TOPICS; idx++) {
        if (pub_topics[idx] == topic) {
            return idx;
        }
    }
    for (idx = 0; idx < RF_PUB_TOPICS; idx++) {
        if (pub_topics[idx] == 0) {
            return idx;
        }
    }
    idx = pub_next;
    pub_next = (uint8_t)(idx + 1 < RF_PUB_TOPICS ? idx + 1 : 0);
    return idx;
}

// Build the next message the request needs, and make it due.
static void next_message(void) {
    if (!registered) {
        for (uint8_t i = 0; i < RF_PUB_TOPICS; i++) {
            pub_topics[i] = 0;          // HELLO clears the bridge's topic table
        }
        tx[4] = RF_PROTO_VERSION;
        tx[5] = 0;                      // wake_ms = 0: never listens between exchanges, so the
        tx[6] = 0;                      // bridge must not try to wake it (until subscribing)
        finish_frame(RF_HELLO, 0, 3);
    } else {
        uint8_t idx = find_pub_idx(req_topic);
        tx[4] = idx;
        if (pub_topics[idx] != req_topic) {
            pub_topics[idx] = 0;        // Not known which topic the bridge holds until the ACK
            uint8_t n = 0;
            while (req_topic[n]) {      // Length checked by client_publish()
                tx[5 + n] = (uint8_t)req_topic[n];
                n++;
            }
            finish_frame(RF_TOPIC, 0, 1 + n);
        } else {
            for (uint8_t i = 0; i < req_len; i++) {
                tx[5 + i] = req_payload[i];
            }
            finish_frame(RF_PUB, (req_flags & CLIENT_PUB_RETAIN) ? RF_F_RETAIN : 0, 1 + req_len);
        }
    }
    tx_attempt = 1;
    state = ST_SEND;
}

// ---------------------------------------------------------------------------
// Results
// ---------------------------------------------------------------------------

// Always the last thing done in a step: the handler may call client_publish().
static void emit(client_event_type_t type, uint8_t id, client_fail_t reason, uint8_t tries) {
    if (handler) {
        client_event_t ev;
        ev.type = type;
        ev.id = id;
        ev.reason = reason;
        ev.tries = tries;
        ev.rssi = reason == CLIENT_FAIL_NO_ACK ? 0 : link_rssi_dbm;    // Of the ACK just read
        handler(&ev);
    }
}

static void finish_request(client_event_type_t type, client_fail_t reason) {
    timer_stop();
    link_power_down();
    state = ST_IDLE;
    emit(type, req_id, reason, tx_attempt);
}

// This attempt failed (no ACK, channel busy or bridge busy): back off and try again, or give
// up and report 'reason'. Retries keep the seq. The bridge does not remember the seq of a
// message it answered with BUSY, so it handles the retry as new.
static void attempt_failed(client_fail_t reason) {
    if (tx_attempt >= RF_UPLINK_ATTEMPTS) {
        finish_request(CLIENT_EV_PUBLISH_FAILED, reason);
        return;
    }
    tx_attempt++;
    link_power_down();
    timer_start(BACKOFF_MIN_COUNTS +
                rand16() % (uint16_t)(BACKOFF_MAX_COUNTS - BACKOFF_MIN_COUNTS + 1u));
    state = ST_BACKOFF;
}

// The bridge has ACKed the message in tx.
static void on_ack(uint8_t status) {
    uint8_t type = tx[2] >> 4;
    uint8_t tries = tx_attempt;         // next_message() resets it

    timer_stop();
    link_idle();
    log_up();
    put_status(status);
    put_rssi();
    lib_log_puts("\r\n");

    switch (status) {
    case RF_ST_OK:
        if (type == RF_PUB) {
            finish_request(CLIENT_EV_PUBLISH_OK, CLIENT_FAIL_NONE);
        } else if (type == RF_TOPIC) {
            pub_topics[tx[4]] = req_topic;
            next_message();
        } else {
            registered = 1;
            next_message();
            emit(CLIENT_EV_REGISTERED, 0, CLIENT_FAIL_NONE, tries);
        }
        break;

    case RF_ST_UNKNOWN_CLIENT:
    case RF_ST_UNKNOWN_IDX:
        // The bridge has lost our state (e.g. it rebooted): register again, but only once.
        registered = 0;
        if (req_restarted) {
            finish_request(CLIENT_EV_PUBLISH_FAILED, CLIENT_FAIL_REJECTED);
        } else {
            req_restarted = 1;
            next_message();
        }
        break;

    case RF_ST_BUSY:
        attempt_failed(CLIENT_FAIL_BUSY);
        break;

    default:
        finish_request(CLIENT_EV_PUBLISH_FAILED, CLIENT_FAIL_REJECTED);
        break;
    }
}

// ---------------------------------------------------------------------------
// Steps, one per state
// ---------------------------------------------------------------------------

static void step_begin(void) {
    // The radio may have been asleep for days: check it, and recalibrate for the present
    // supply voltage and temperature.
    if (!link_check()) {
        lib_log_puts("CC1101 lost its configuration, reconfiguring\r\n");
        link_init();
    } else {
        link_calibrate();
    }
    next_message();
}

static void step_send(void) {
    link_send(tx, tx_len);              // Clears link_event
    timer_start(PACKET_COUNTS);
    state = ST_SENDING;
}

static void step_sending(void) {
    uint8_t expired = timer_event;
    if (!expired) {
        if (!link_event) {
            return;                     // Woken by something else
        }
        link_clear_event();
        if (RADIO_GDO2) {
            return;                     // Another packet has already begun: its end raises
        }                               // link_event again
    }

    uint8_t r = link_sent();
    if (r == LINK_SENDING && !expired) {
        return;
    }
    if (r == LINK_OK) {
        ack_extended = 0;
        timer_start(ACK_COUNTS);
        state = ST_WAIT_ACK;
        link_event = 1;                 // If we were slow to get here, the ACK may already be in
        return;                         // the FIFO: look once before sleeping
    }
    log_up();
    lib_log_puts(r == LINK_BUSY ? "channel busy\r\n" : "radio error\r\n");
    attempt_failed(CLIENT_FAIL_NO_ACK);
}

static void step_wait_ack(void) {
    uint8_t expired = timer_event;      // Before looking at the radio, so an ACK always wins
    uint8_t len;

    while ((len = link_poll()) != 0) {
        const uint8_t *f = LINK_FRAME;
        if (len >= RF_HDR_LEN + 1 && f[0] == ID_HI && f[1] == ID_LO && (f[2] & RF_F_DN) &&
                f[2] >> 4 == RF_ACK && f[3] == tx[3]) {
            on_ack(f[4]);
            return;
        }
        log_other(len);                 // Not ours: keep waiting, with the timer still running
    }
    if (!expired) {
        return;
    }

    if (RADIO_GDO2) {
        // A packet is arriving, perhaps the ACK: give it time to finish, but only once, in
        // case GDO2 is stuck.
        if (!ack_extended) {
            ack_extended = 1;
            timer_start(PACKET_COUNTS);
            return;
        }
    } else {
        __delay_us(10);                 // GDO2 may have fallen only now: let the ISR run
        if (link_event) {
            return;                     // A packet ended since link_poll(): read it next step
        }
    }
    log_up();
    lib_log_puts("no ACK\r\n");
    attempt_failed(CLIENT_FAIL_NO_ACK);
}

// ---------------------------------------------------------------------------
// API
// ---------------------------------------------------------------------------

void client_start(client_handler_t h) {
    CLRWDT();
    handler = h;
    registered = 0;

    lib_log_puts("rfclient " RFCLIENT_VERSION ", ID ");
    lib_log_puthex(ID_HI);
    lib_log_puthex(ID_LO);
    lib_log_puts("\r\n");

#if RF_LOG_LIBRARY
    radio_check();                      // Only logs what it finds
#endif

    lib_log_puts("CC1101 config: ");
    uint8_t errors = link_init();
    if (errors == 0) {
        lib_log_puts("OK\r\n");
    } else if (errors == 0xFF) {
        lib_log_puts("no response\r\n");
    } else {
        lib_log_puts("readback errors\r\n");
    }

    rng = link_noise() ^ RF_CLIENT_ID;
    if (rng == 0) {
        rng = 0xACE1;
    }
    up_seq = (uint8_t)rand16();
    link_power_down();

    // GDO2 falling edge = end of packet.
    GDO2_IOC_POS = 0;
    GDO2_IOC_NEG = 1;
    link_clear_event();
    PIE0bits.IOCIE = 1;
    timer_init();

    state = ST_IDLE;
}

// Runs in interrupt context: no SPI, no callbacks, nothing shared but the two events.
void client_isr(void) {
    if (GDO2_IOC_FLAG) {
        GDO2_IOC_FLAG = 0;
        link_event = 1;
    }
    if (PIR0bits.TMR0IF) {
        PIR0bits.TMR0IF = 0;
        timer_event = 1;
    }
}

void client_run(void) {
    CLRWDT();
    switch (state) {
    case ST_BEGIN:
        step_begin();
        break;
    case ST_SEND:
        step_send();
        break;
    case ST_SENDING:
        step_sending();
        break;
    case ST_WAIT_ACK:
        step_wait_ack();
        break;
    case ST_BACKOFF:
        link_clear_event();             // The radio is asleep, so this is no packet
        if (timer_event) {
            timer_stop();
            state = ST_SEND;
        }
        break;
    case ST_IDLE:
        link_clear_event();             // A leftover event would stop the PIC from sleeping
        timer_stop();
        break;
    default:
        break;
    }
}

uint8_t client_can_sleep(void) {
    return state != ST_BEGIN && state != ST_SEND && !link_event && !timer_event;
}

uint8_t client_publish(const char *topic, const uint8_t *payload, uint8_t len, uint8_t flags) {
    if (state != ST_IDLE || len > RF_MAX_STR) {
        return 0;
    }
    uint8_t n = 0;
    while (topic[n]) {
        if (++n > RF_MAX_STR) {
            return 0;
        }
    }
    if (n == 0) {
        return 0;
    }

    req_topic = topic;
    for (uint8_t i = 0; i < len; i++) {
        req_payload[i] = payload[i];
    }
    req_len = len;
    req_flags = flags;
    req_restarted = 0;
    if (++req_id == 0) {
        req_id = 1;
    }
    state = ST_BEGIN;
    return req_id;
}
