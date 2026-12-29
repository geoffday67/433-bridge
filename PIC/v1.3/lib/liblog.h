/*
 * liblog.h - The library's own log messages and its idle calls. Internal: applications
 * use client_set_log() and client_set_idle() in rfclient.h.
 *
 * Messages go to the application's log callback, and nowhere if there is none. The
 * library never touches a UART. With RF_LOG_LIBRARY = 0 the messages are not built.
 */
#ifndef LIBLOG_H
#define LIBLOG_H

#include <stdint.h>
#include "rfclient_cfg.h"

void lib_idle(void);                // Call in wait loops: lets the application send log output

#if RF_LOG_LIBRARY
void lib_log_putc(char c);
void lib_log_puts(const char *s);
void lib_log_puthex(uint8_t v);     // "0x" and two hex digits
void lib_log_putdec(int16_t v);
#else
#define lib_log_putc(c)     ((void)0)
#define lib_log_puts(s)     ((void)0)
#define lib_log_puthex(v)   ((void)0)
#define lib_log_putdec(v)   ((void)0)
#endif

#endif
