/*
 * rflog.c - Buffered log output on EUSART1 TX.
 */

#include "board.h"
#include "rflog.h"

#if RF_LOG

// 256 bytes so that uint8_t indices wrap on their own. XC8 places an object larger
// than a bank in linear data memory.
static char    tx_ring[256];
static uint8_t tx_head;                 // Next free slot
static uint8_t tx_tail;                 // Next character to send

void log_init(void) {
    // 8N1, asynchronous, BRGH = 1, BRG16 = 1: baud = FOSC / (4 * (n + 1)).
    BAUD1CON = 0b00001000;              // BRG16 = 1, SCKP = 0 (TX idles high)
    SP1BRGH  = 0;
    SP1BRGL  = LOG_SPBRG;
    TX1STA   = 0b00100100;              // TXEN = 1, SYNC = 0, BRGH = 1
    RC1STA   = 0b10000000;              // SPEN = 1 (receiver left disabled)
}

// TX1IF is only valid from the second instruction cycle after a write to TX1REG;
// the call overhead between two calls covers that.
void log_service(void) {
    if (tx_tail != tx_head && PIR1bits.TX1IF) {
        TX1REG = tx_ring[tx_tail];
        tx_tail++;
    }
}

void log_putc(char c) {
    uint8_t next = (uint8_t)(tx_head + 1);
    while (next == tx_tail) {           // Ring full: make room
        log_service();
    }
    tx_ring[tx_head] = c;
    tx_head = next;
}

void log_puts(const char *s) {
    while (*s) {
        log_putc(*s++);
    }
}

void log_puthex(uint8_t v) {
    static const char hex[] = "0123456789ABCDEF";
    log_puts("0x");
    log_putc(hex[v >> 4]);
    log_putc(hex[v & 0x0F]);
}

void log_putdec(int16_t v) {
    char buf[6];
    uint8_t i = 0;
    uint16_t u;

    if (v < 0) {
        log_putc('-');
        u = (uint16_t)(-v);
    } else {
        u = (uint16_t)v;
    }
    do {
        buf[i++] = (char)('0' + u % 10);
        u /= 10;
    } while (u);
    while (i) {
        log_putc(buf[--i]);
    }
}

// Needed before SLEEP, which stops the clock mid-character otherwise.
void log_flush(void) {
    while (tx_tail != tx_head) {
        log_service();
    }
    while (!TX1STAbits.TRMT);
}

void log_idle(uint8_t before_sleep) {
    if (before_sleep) {
        log_flush();
    } else {
        log_service();
    }
}

#endif
