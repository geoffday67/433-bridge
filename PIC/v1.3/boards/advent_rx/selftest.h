/*
 * selftest.h - Startup check of the PIC16F15225's solder joints. From Advent lights Radio.X.
 */
#ifndef SELFTEST_H
#define SELFTEST_H

#include <stdint.h>

void    selftest_pins(void);    // Called by board_init(), before pins_init()
uint8_t selftest_run(void);     // Call after board_init(); returns the failure count

#endif
