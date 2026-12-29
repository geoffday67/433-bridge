/*
 * rfclient.c - Client side of the MQTT bridge radio protocol.
 *
 * Exchanges (radio-protocol.md):
 *   Uplink   HELLO / SUB / PING with CCA, then up to RF_ACK_WAIT_MS for the bridge's
 *            ACK; RF_UPLINK_ATTEMPTS tries with a random back-off between them.
 *            An ACK with PENDING set is followed by queued downlink PUBs, no wake-up.
 *   Downlink A PUB arrives after the bridge's long preamble (WOR) or after PENDING.
 *            The ACK goes out first, then the message is handled; MORE means another
 *            PUB follows within RF_FOLLOW_RX_MS.
 *   Publish  TOPIC gives the topic an idx once per registration, then PUB uses the idx.
 *   Recovery UNKNOWN_CLIENT / UNKNOWN_IDX: HELLO and SUB (and TOPIC) again, then retry.
 *
 * Sequence numbers: the uplink seq increments for every new message (retries keep
 * it), including across HELLO, so a HELLO never repeats the seq of the message
 * before it. The last downlink seq is remembered; a repeat is ACKed again with the
 * same status and not handled again. HELLO resets downlink tracking, as the bridge
 * restarts its downlink seq at 0.
 *
 * Power: between exchanges the PIC sleeps and the CC1101 is in wake-on-radio. The
 * PIC wakes on GDO2 falling (end of a packet, through IOC) or Timer0 (LFINTOSC,
 * asynchronous, every RF_PING_INTERVAL_S). Each Timer0 period checks that the radio
 * still holds its configuration, recalibrates it, then PINGs the bridge, or retries
 * registration if that has not succeeded yet.
 */

#include "board.h"
#include "rfclient_cfg.h"
#include "liblog.h"
#include "cc1101.h"
#include "rflink.h"
#include "rf_proto.h"
#include "rfclient.h"

#define NO_ACK      0xFF        // send_msg() result: no ACK after every attempt

#define ID_HI       ((uint8_t)(RF_CLIENT_ID >> 8))
#define ID_LO       ((uint8_t)(RF_CLIENT_ID & 0xFF))

// Timer0: LFINTOSC (31 kHz) / 32768 = 0.946 Hz, 8-bit mode with TMR0H as the period
// (TMR0L counts 0..TMR0H, so TMR0H + 1 counts per period).
#define T0_COUNTS   ((RF_PING_INTERVAL_S * 31000UL + 16384UL) / 32768UL)   // 60 s -> 57
#if T0_COUNTS < 1 || T0_COUNTS > 256
#error "RF_PING_INTERVAL_S out of range (1..270)"
#endif

uint8_t client_registered;

static uint8_t  tx[RF_MAX_FRAME];   // Uplink frame being sent
static uint8_t  ack_frame[5];
static uint8_t  up_seq;
static uint8_t  dn_last_seq;
static uint8_t  dn_last_status;
static uint8_t  dn_seq_valid;
static uint8_t  register_due;
static uint8_t  radio_asleep;       // 1: client_sleep() has put the CC1101 in SLEEP
static const char *pub_topics[RF_PUB_TOPICS];   // Topic the bridge holds for each idx; 0 = none
static uint8_t  pub_next;           // Next idx to reuse when all are taken
static uint16_t rng;

static client_log_fn  log_fn;       // 0 = the library's messages go nowhere
static client_idle_fn idle_fn;      // 0 = none

#if RF_LOG_LIBRARY
static const char *const type_names[] = {
    "HELLO", "TOPIC", "SUB", "UNSUB", "PUB", "PING", "ACK", "WAKE"
};
#endif

// ---------------------------------------------------------------------------
// Application callbacks for the log
// ---------------------------------------------------------------------------

void client_set_log(client_log_fn log) {
    log_fn = log;
}

void client_set_idle(client_idle_fn idle) {
    idle_fn = idle;
}

void lib_idle(void) {
    if (idle_fn) {
        idle_fn(0);
    }
}

static void before_sleep(void) {
    if (idle_fn) {
        idle_fn(1);
    }
}

#if RF_LOG_LIBRARY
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
#endif

// Each inner step is 100 us of delay plus the loop and call overhead, so this runs
// a little long; nothing here needs better.
static void wait_ms(uint16_t ms) {
    while (ms--) {
        for (uint8_t i = 0; i < 10; i++) {
            lib_idle();
            __delay_us(100);
        }
    }
}

// 16-bit xorshift (7, 9, 8)
static uint16_t rand16(void) {
    rng ^= rng << 7;
    rng ^= rng >> 9;
    rng ^= rng << 8;
    return rng;
}

#if RF_LOG_LIBRARY
static void put_status(uint8_t st) {
    switch (st) {
    case RF_ST_OK:              lib_log_puts("OK"); break;
    case RF_ST_UNKNOWN_CLIENT:  lib_log_puts("UNKNOWN_CLIENT"); break;
    case RF_ST_UNKNOWN_IDX:     lib_log_puts("UNKNOWN_IDX"); break;
    case RF_ST_REJECTED:        lib_log_puts("REJECTED"); break;
    case RF_ST_BUSY:            lib_log_puts("BUSY"); break;
    case NO_ACK:                lib_log_puts("no ACK"); break;
    default:                    lib_log_puts("status "); lib_log_puthex(st); break;
    }
}

static void put_rssi(void) {
    lib_log_puts(" RSSI ");
    lib_log_putdec(link_rssi_dbm);
}
#else
#define put_status(st)  ((void)0)
#define put_rssi()      ((void)0)
#endif

// A frame from the bridge to this client.
static uint8_t frame_for_us(uint8_t len) {
    const uint8_t *f = LINK_FRAME;
    return len >= RF_HDR_LEN && f[0] == ID_HI && f[1] == ID_LO && (f[2] & RF_F_DN);
}

static uint8_t frame_type(void) {
    return LINK_FRAME[2] >> 4;
}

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

// ACK a downlink frame. Retried if the channel is busy; the bridge waits only
// RF_ACK_WAIT_MS, so the retries are close together.
static uint8_t send_ack(uint8_t seq, uint8_t status) {
    ack_frame[0] = ID_HI;
    ack_frame[1] = ID_LO;
    ack_frame[2] = RF_ACK << 4;
    ack_frame[3] = seq;
    ack_frame[4] = status;
    uint8_t r = LINK_BUSY;
    for (uint8_t i = 0; i < RF_ACK_TX_TRIES; i++) {
        r = link_send(ack_frame, sizeof ack_frame);
        if (r == LINK_OK) {
            break;
        }
        __delay_ms(1);
    }
    return r;
}

// Handle a downlink PUB for this client (in LINK_FRAME). Returns 1 if MORE is set.
static uint8_t handle_pub(uint8_t len) {
    const uint8_t *f = LINK_FRAME;
    uint8_t flags = f[2] & 0x07;
    uint8_t seq = f[3];
#if RF_LOG_LIBRARY
    int16_t rssi = link_rssi_dbm;
#endif

    if (len < RF_HDR_LEN + 1) {
        lib_log_puts("DN PUB: no idx, ignored\r\n");
        return 0;
    }
    uint8_t idx = f[4];
    uint8_t dup = dn_seq_valid && seq == dn_last_seq;
    uint8_t status = dup ? dn_last_status : (idx < client_nsubs ? RF_ST_OK : RF_ST_UNKNOWN_IDX);

    // ACK before anything else.
    uint8_t r = send_ack(seq, status);

#if RF_LOG_LIBRARY
    lib_log_puts("DN PUB seq ");
    lib_log_puthex(seq);
    lib_log_puts(" idx ");
    lib_log_putdec(idx);
    if (flags & RF_F_RETAINED) lib_log_puts(" RETAINED");
    if (flags & RF_F_TRUNC)    lib_log_puts(" TRUNC");
    if (flags & RF_F_MORE)     lib_log_puts(" MORE");
    lib_log_puts(" '");
    for (uint8_t i = 5; i < len && i < 5 + 32; i++) {
        char c = (char)f[i];
        lib_log_putc((c >= 0x20 && c < 0x7F) ? c : '.');
    }
    lib_log_puts("' RSSI ");
    lib_log_putdec(rssi);
    lib_log_puts(dup ? ", duplicate, ACK " : ", ACK ");
    put_status(status);
    if (r != LINK_OK) {
        lib_log_puts(r == LINK_BUSY ? " not sent (channel busy)" : " not sent (radio error)");
    }
    lib_log_puts("\r\n");
#else
    (void)r;
#endif

    if (!dup) {
        dn_last_seq = seq;
        dn_last_status = status;
        dn_seq_valid = 1;
        if (status == RF_ST_OK) {
            uint8_t mflags = 0;
            if (flags & RF_F_RETAINED) mflags |= CLIENT_MSG_RETAINED;
            if (flags & RF_F_TRUNC)    mflags |= CLIENT_MSG_TRUNC;
            client_on_message(idx, f + 5, len - 5, mflags);
        }
    }
    return (flags & RF_F_MORE) != 0;
}

// After PENDING or MORE: receive PUBs until one arrives without MORE, or nothing
// arrives within RF_FOLLOW_RX_MS.
static void receive_pubs(void) {
    uint8_t others = 0;
    while (others < 4) {
        CLRWDT();
        uint8_t len = link_receive(RF_FOLLOW_RX_MS);
        if (len == 0) {
            lib_log_puts("DN: nothing more received\r\n");
            return;
        }
        if (frame_for_us(len) && frame_type() == RF_PUB) {
            if (!handle_pub(len)) {
                return;
            }
        } else {
            log_other(len);
            others++;
        }
    }
}

// Wait for the bridge's ACK to uplink 'seq'. Returns 1 with the ACK in LINK_FRAME.
static uint8_t wait_ack(uint8_t seq) {
    for (uint8_t i = 0; i < 4; i++) {
        uint8_t len = link_receive(RF_ACK_WAIT_MS);
        if (len == 0) {
            return 0;
        }
        if (frame_for_us(len) && frame_type() == RF_ACK && LINK_FRAME[3] == seq &&
                len >= RF_HDR_LEN + 1) {
            return 1;
        }
        log_other(len);
    }
    return 0;
}

// Send the uplink frame in tx (body of 'blen' bytes already at tx + 4) with a new
// seq, and wait for its ACK. Collects queued messages if the ACK has PENDING.
// Returns the ACK status or NO_ACK.
static uint8_t send_msg(uint8_t type, uint8_t flags, uint8_t blen) {
    uint8_t len = RF_HDR_LEN + blen;
    radio_asleep = 0;                   // link_send() wakes it
    tx[0] = ID_HI;
    tx[1] = ID_LO;
    tx[2] = (uint8_t)(type << 4 | flags);
    tx[3] = ++up_seq;

    for (uint8_t attempt = 1; attempt <= RF_UPLINK_ATTEMPTS; attempt++) {
        CLRWDT();
        if (attempt > 1) {
            link_idle();
            wait_ms(RF_BACKOFF_MIN_MS + rand16() % (RF_BACKOFF_MAX_MS - RF_BACKOFF_MIN_MS + 1));
        }

        uint8_t r = link_send(tx, len);
        if (r == LINK_OK && wait_ack(tx[3])) {
            uint8_t status = LINK_FRAME[4];
            uint8_t pending = LINK_FRAME[2] & RF_F_PENDING;
            lib_log_puts("UP ");
            lib_log_puts(type_names[type]);
            lib_log_puts(" seq ");
            lib_log_puthex(tx[3]);
            lib_log_puts(": ");
            put_status(status);
            if (pending) lib_log_puts(" PENDING");
            lib_log_puts(", try ");
            lib_log_putdec(attempt);
            put_rssi();
            lib_log_puts("\r\n");
            if (pending) {
                receive_pubs();
            }
            link_idle();
            return status;
        }

        lib_log_puts("UP ");
        lib_log_puts(type_names[type]);
        lib_log_puts(" seq ");
        lib_log_puthex(tx[3]);
        lib_log_puts(" try ");
        lib_log_putdec(attempt);
        lib_log_puts(r == LINK_OK ? ": no ACK\r\n" : r == LINK_BUSY ? ": channel busy\r\n" : ": radio error\r\n");
    }
    link_idle();
    return NO_ACK;
}

uint8_t client_register(void) {
    client_registered = 0;
    for (uint8_t i = 0; i < RF_PUB_TOPICS; i++) {
        pub_topics[i] = 0;              // HELLO clears the bridge's topic table
    }

    tx[4] = RF_PROTO_VERSION;
    tx[5] = (uint8_t)(RF_WAKE_MS >> 8);
    tx[6] = (uint8_t)(RF_WAKE_MS & 0xFF);
    uint8_t st = send_msg(RF_HELLO, 0, 3);
    if (st != RF_ST_OK) {
        lib_log_puts("Register: HELLO failed (");
        put_status(st);
        lib_log_puts(")\r\n");
        return 0;
    }
    dn_seq_valid = 0;                   // The bridge's downlink seq restarts at 0

    for (uint8_t idx = 0; idx < client_nsubs; idx++) {
        const char *s = client_subs[idx];
        uint8_t n = 0;
        tx[4] = idx;
        while (s[n]) {
            if (n >= RF_MAX_STR) {
                lib_log_puts("Register: filter too long\r\n");
                return 0;
            }
            tx[5 + n] = (uint8_t)s[n];
            n++;
        }
        st = send_msg(RF_SUB, 0, 1 + n);
        if (st != RF_ST_OK) {
            lib_log_puts("Register: SUB ");
            lib_log_putdec(idx);
            lib_log_puts(" '");
            lib_log_puts(s);
            lib_log_puts("' failed (");
            put_status(st);
            lib_log_puts(")\r\n");
            return 0;
        }
    }

    client_registered = 1;
    lib_log_puts("Register: done\r\n");
    return 1;
}

uint8_t client_ping(void) {
    uint8_t st = send_msg(RF_PING, 0, 0);
    if (st == RF_ST_UNKNOWN_CLIENT || st == RF_ST_UNKNOWN_IDX) {
        // The bridge has lost our state (e.g. it rebooted): register again and retry.
        lib_log_puts("PING: bridge does not know us, registering again\r\n");
        if (!client_register()) {
            return 0;
        }
        st = send_msg(RF_PING, 0, 0);
    }
    return st == RF_ST_OK;
}

// Copy a string into the uplink body after the idx. Returns its length, 0xFF if too long.
static uint8_t put_topic(const char *s) {
    uint8_t n = 0;
    while (s[n]) {
        if (n >= RF_MAX_STR) {
            return 0xFF;
        }
        tx[5 + n] = (uint8_t)s[n];
        n++;
    }
    return n;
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

uint8_t client_publish(const char *topic, const uint8_t *payload, uint8_t len, uint8_t flags) {
    if (len > RF_MAX_STR) {
        return 0;
    }

    // The radio may have been asleep for days: check it, and recalibrate for the
    // present supply voltage and temperature.
    radio_asleep = 0;
    if (!link_check()) {
        lib_log_puts("CC1101 lost its configuration, reconfiguring\r\n");
        link_init();
    } else {
        link_calibrate();
    }

    // Second pass: the bridge had lost our state (e.g. it rebooted), so register again.
    for (uint8_t pass = 0; pass < 2; pass++) {
        uint8_t st;
        if (!client_registered && !client_register()) {
            return 0;
        }

        uint8_t idx = find_pub_idx(topic);
        if (pub_topics[idx] != topic) {
            uint8_t n = put_topic(topic);
            if (n == 0xFF) {
                lib_log_puts("PUB: topic too long\r\n");
                return 0;
            }
            tx[4] = idx;
            st = send_msg(RF_TOPIC, 0, 1 + n);
            if (st == RF_ST_UNKNOWN_CLIENT) {
                client_registered = 0;
                continue;
            }
            if (st != RF_ST_OK) {
                pub_topics[idx] = 0;    // Not known which topic the bridge holds now
                return 0;
            }
            pub_topics[idx] = topic;
        }

        tx[4] = idx;
        for (uint8_t i = 0; i < len; i++) {
            tx[5 + i] = payload[i];
        }
        st = send_msg(RF_PUB, (flags & CLIENT_PUB_RETAIN) ? RF_F_RETAIN : 0, 1 + len);
        if (st == RF_ST_OK) {
            return 1;
        }
        if (st != RF_ST_UNKNOWN_CLIENT && st != RF_ST_UNKNOWN_IDX) {
            return 0;                   // No ACK, BUSY or REJECTED: up to the caller
        }
        client_registered = 0;
    }
    return 0;
}

// A packet woke the PIC from WOR.
static void on_wake(void) {
    uint8_t len = link_read();
    if (len == 0) {
        return;
    }
    if (!frame_for_us(len)) {
        log_other(len);
        return;
    }
    if (frame_type() != RF_PUB) {
        lib_log_puts("DN: unexpected ");
        lib_log_puts(type_names[frame_type() & 0x07]);
        lib_log_puts(", ignored\r\n");
        return;
    }
    if (handle_pub(len)) {
        receive_pubs();
    }
    link_idle();
}

static void timer_init(void) {
    T0CON0 = 0;                         // Off while configuring
    T0CON1 = 0b10011111;                // CS = 100 LFINTOSC, ASYNC = 1 (runs in Sleep), CKPS = 1:32768
    TMR0H  = (uint8_t)(T0_COUNTS - 1);
    TMR0L  = 0;
    T0CON0 = 0b10000000;                // EN = 1, MD16 = 0 (8-bit), OUTPS = 1:1
    PIR0bits.TMR0IF = 0;
    PIE0bits.TMR0IE = 1;                // Wakes from Sleep; GIE stays clear, so no ISR
}

void client_start(void) {
    CLRWDT();
    lib_log_puts("rfclient " RFCLIENT_VERSION ", ID ");
    lib_log_puthex(ID_HI);
    lib_log_puthex(ID_LO);
    lib_log_puts("\r\n");

    radio_check();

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

    // GDO2 falling edge = end of packet. With GIE clear there is no ISR:
    // the interrupt just wakes the PIC from SLEEP and execution carries on.
    GDO2_IOC_POS = 0;
    GDO2_IOC_NEG = 1;
    GDO2_IOC_FLAG = 0;
    PIE0bits.IOCIE = 1;
    timer_init();

    register_due = 1;
}

uint8_t client_poll(void) {
    uint8_t events = 0;

    CLRWDT();
    if (register_due) {
        register_due = 0;
        if (!client_registered) {       // client_publish() may have done it already
            client_register();          // On failure, retried at the next Timer0 period
        }
    }

    link_sleep_listen();                // Clears the GDO2 IOC flag
    before_sleep();
    SLEEP();
    NOP();

    if (GDO2_IOC_FLAG) {
        GDO2_IOC_FLAG = 0;
        on_wake();
        events |= CLIENT_EV_RADIO;
    }

    if (PIR0bits.TMR0IF) {
        PIR0bits.TMR0IF = 0;
        if (!link_check()) {
            lib_log_puts("CC1101 lost its configuration: ");
            uint8_t errors = link_init();
            lib_log_puts(errors == 0 ? "reconfigured\r\n" : "reconfigure failed\r\n");
            (void)errors;
        } else {
            link_calibrate();
        }
        if (client_registered) {
            client_ping();
        } else {
            register_due = 1;
        }
        events |= CLIENT_EV_TICK;
    }
    return events;
}

uint8_t client_sleep(uint8_t wake_s) {
    CLRWDT();
    if (!radio_asleep) {
        // SLEEP keeps the configuration except TEST0-2 (left at their reset values) and
        // PATABLE entries other than [0] (not used).
        link_idle();
        radio_strobe(CC1101_SPWD);      // Takes effect as CSn goes high
        radio_asleep = 1;
    }
    GDO2_IOC_FLAG = 0;                  // Set by the packets just exchanged; would stop SLEEP

    // Timer0 off also stops LFINTOSC in Sleep. 121 / 128 = 0.945 counts per second.
    T0CON0 = 0;
    PIR0bits.TMR0IF = 0;
    if (wake_s) {
        uint8_t counts = (uint8_t)(((uint16_t)wake_s * 121u) >> 7);
        TMR0H  = counts ? counts - 1 : 0;
        TMR0L  = 0;
        T0CON0 = 0b10000000;            // EN = 1, MD16 = 0 (8-bit), OUTPS = 1:1
    }

    before_sleep();
    SLEEP();
    NOP();

    if (PIR0bits.TMR0IF) {
        PIR0bits.TMR0IF = 0;
        return CLIENT_EV_TICK;
    }
    return 0;
}
