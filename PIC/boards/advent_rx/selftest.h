/*
 * selftest.h - Startup check of the PIC16F15225's solder joints. From Advent lights Radio.X.
 *
 * Both functions do nothing unless rfclient_config.h sets BOARD_SELFTEST to 1.
 */
#ifndef SELFTEST_H
#define SELFTEST_H

#include <stdint.h>

void    selftest_pins(void);    // Called by board_init(), before pins_init()
uint8_t selftest_run(void);     // Call after board_init(); returns the failure count (0 if not built)

#endif
