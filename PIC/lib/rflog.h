/*
 * rflog.h - Serial log for applications: buffered output on EUSART1 TX (pin mapped by the
 * board), 8N1 at the board's LOG_SPBRG rate.
 *
 * This is an optional helper on the application's side. The radio library does not use it;
 * to see the library's own messages here, call client_set_log(log_puts).
 *
 * log_puts() etc. only copy into a 256-byte RAM ring, so logging does not hold up the
 * main loop. The main loop sends it: call log_service() on every pass, and do not sleep
 * while log_busy(), as Sleep stops the UART. If the ring is full, log_putc() waits for
 * space.
 *
 * With RF_LOG = 0 every log_ function is an empty macro and no UART code is built.
 */
#ifndef RFLOG_H
#define RFLOG_H

#include <stdint.h>
#include "rfclient_cfg.h"

#if RF_LOG
void log_init(void);
void log_putc(char c);
void log_puts(const char *s);
void log_puthex(uint8_t v);         // "0x" and two hex digits
void log_putdec(int16_t v);
void log_service(void);             // Send one buffered character if the transmitter is free
void log_flush(void);               // Send everything; returns when the last stop bit is out
uint8_t log_busy(void);             // 1 until everything has been sent, last stop bit included
#else
#define log_init()          ((void)0)
#define log_putc(c)         ((void)0)
#define log_puts(s)         ((void)0)
#define log_puthex(v)       ((void)0)
#define log_putdec(v)       ((void)0)
#define log_service()       ((void)0)
#define log_flush()         ((void)0)
#define log_busy()          0
#endif

#endif
