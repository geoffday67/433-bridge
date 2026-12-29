/*
 * board.h - Advent lights receiver PCB (advent_rx v1): PIC16F15225 + Ebyte E07 (CC1101).
 *
 * What the rfclient library needs from a board header:
 *   _XTAL_FREQ                     for __delay_us() / __delay_ms()
 *   RADIO_CS, RADIO_SO, RADIO_GDO2 CC1101 CSn (output latch), SO/MISO and GDO2 (inputs)
 *   GDO2_IOC_POS / _NEG / _FLAG    interrupt-on-change bits of the GDO2 pin
 *   LOG_SPBRG                      EUSART1 baud setting (BRG16 = 1, BRGH = 1), if RF_LOG = 1
 * and from board_init(): clock, MSSP1 (SPI) and EUSART1 TX pins mapped through PPS,
 * spi_init() and log_init() called.
 */
#ifndef BOARD_H
#define BOARD_H

#define _XTAL_FREQ 4000000     // Must match OSCFRQ set in clock_init() (HFINTOSC 4 MHz)

#include <xc.h>
#include <stdint.h>

// Radio
#define RADIO_CS        LATCbits.LATC3      // CC1101 CSn, active low
#define RADIO_SO        PORTAbits.RA4       // CC1101 SO/MISO, read directly to see CHIP_RDYn
#define RADIO_GDO2      PORTAbits.RA5       // CC1101 GDO2
#define GDO2_IOC_POS    IOCAPbits.IOCAP5    // Interrupt-on-change enables and flag for GDO2
#define GDO2_IOC_NEG    IOCANbits.IOCAN5
#define GDO2_IOC_FLAG   IOCAFbits.IOCAF5

// J3 (RC2, through R3): the LED connector on the trees. Output, high = on.
#define J3_OUT          LATCbits.LATC2

// EUSART1 baud rate generator (BRG16 = 1, BRGH = 1): baud = 4 MHz / (4 * (n + 1)).
#define LOG_SPBRG       25                  // 38462 baud (+0.16 %): log out on RC1 (TP1)

// WDTCON: watchdog runs while awake only (WDTE = NSLEEP in board.c), so it catches a
// hang in an exchange but costs nothing in Sleep. PS = 01101: 8 s nominal.
#define WDTCON_VALUE    (0b01101 << 1)

// Clock, watchdog period, 250 ms supply settling, pin self-test (part 1), pins,
// SPI and log. Call first in main(); then selftest_run() if wanted.
void board_init(void);

void clock_init(void);
void pins_init(void);

#endif
