/*
 * board.c - Advent lights receiver PCB: configuration bits, clock, pins, board_init().
 * From Advent lights Radio.X (RX build); WDTE changed to NSLEEP.
 */

// CONFIG1
#pragma config FEXTOSC = OFF    // External Oscillator Mode Selection bits (Oscillator not enabled; RA5 free for I/O)
#pragma config RSTOSC = HFINTOSC_32MHZ // Power-up Default Value for COSC bits
#pragma config CLKOUTEN = OFF   // Clock Out Enable bit (CLKOUT function is disabled; I/O function on RA4)
#pragma config VDDAR = LO       // VDD Range Analog Calibration Selection bit

// CONFIG2
#pragma config MCLRE = EXTMCLR  // Master Clear Enable bit (If LVP = 0, MCLR pin is MCLR; If LVP = 1, RA3 pin function is MCLR)
#pragma config PWRTS = PWRT_64  // Power-up Timer: hold in reset 64ms after POR/BOR (rides out battery contact bounce)
#pragma config WDTE = NSLEEP    // WDT on while running, suspended in Sleep; period set in WDTCON (board.h)
#pragma config BOREN = NSLEEP   // BOR on while running, off in Sleep (no Sleep current cost); SBOREN ignored
#pragma config BORV = LO        // Brown-out Reset Voltage Selection bit (Brown-out Reset Voltage (VBOR) set to 1.9V)
#pragma config PPS1WAY = ON     // PPSLOCKED One-Way Set Enable bit
#pragma config STVREN = ON      // Stack Overflow/Underflow Reset Enable bit

// CONFIG4
#pragma config BBSIZE = BB512   // Boot Block Size Selection bits (512 words boot block size)
#pragma config BBEN = OFF       // Boot Block Enable bit (Boot Block is disabled)
#pragma config SAFEN = OFF      // SAF Enable bit (SAF is disabled)
#pragma config WRTAPP = OFF     // Application Block Write Protection bit
#pragma config WRTB = OFF       // Boot Block Write Protection bit
#pragma config WRTC = OFF       // Configuration Registers Write Protection bit
#pragma config WRTSAF = OFF     // Storage Area Flash (SAF) Write Protection bit
#pragma config LVP = ON         // Low Voltage Programming Enable bit

// CONFIG5
#pragma config CP = OFF         // User Program Flash Memory Code Protection bit

/*
 * PIC16F15225 (top view)
 *
 *                 +----U----+
 *           VDD --| 1    14 |-- VSS
 *           RA5 --| 2    13 |-- RA0/ICSPDAT
 *           RA4 --| 3    12 |-- RA1/ICSPCLK
 * /MCLR/VPP/RA3 --| 4    11 |-- RA2
 *           RC5 --| 5    10 |-- RC0
 *           RC4 --| 6     9 |-- RC1
 *           RC3 --| 7     8 |-- RC2
 *                 +---------+
 *
 * Receiver PCB pin map
 *   RA5 - GDO2 (IOC wake in WOR)
 *   RA4 - MISO
 *   RC5 - MOSI
 *   RC4 - SCK
 *   RC3 - CS
 *   RC2 - J3_OUT (J3, through R3), high = on
 *   RC1 - UART TX log (TP1)
 *   RC0 - Unused
 *   RA2 - Unused
 *
 * Unused pins are driven low as outputs to avoid floating-input current in Sleep.
 */

#include "board.h"
#include "rfclient_cfg.h"
#include "rflog.h"
#include "rfclient.h"
#include "cc1101.h"
#include "selftest.h"

void clock_init(void) {
    // RSTOSC = HFINTOSC_32MHZ starts with OSCFRQ = 32 MHz; drop to 4 MHz.
    OSCFRQ = 0b010;                     // FRQ = 010: 4 MHz (DS Section 11.3.4)
    while (!OSCSTATbits.HFOR);          // Wait for HFINTOSC to lock at the new frequency
}

void pins_init(void) {
    // Analog select: all digital except the ICSP pins. RA0/RA1 are left analog
    // so their digital input buffers are off when the programmer is unplugged.
    ANSELA = 0b00000011;                // RA0, RA1 analog; RA2-RA5 digital
    ANSELC = 0b00000000;                // All PORTC digital

    // Output latches before enabling drivers, so nothing glitches.
    LATA   = 0b00000000;                // RA2 low
    LATC   = 0b00001010;                // RC3 (CS) high = radio deselected; RC1 (UART TX) high = idle;
                                        // RC4 (SCK) low = idle for CKP=0; RC5 (MOSI), RC2 (J3), RC0 low

    // Directions (1 = input).
    TRISA  = 0b00111011;                // RA0, RA1 (ICSP), RA3 (MCLR), RA4 (MISO), RA5 (GDO2) inputs; RA2 output
    TRISC  = 0b00000000;                // All PORTC outputs (RC2 = J3)

    // Weak pull-ups.
    WPUA   = 0b00010000;                // RA4 MISO (CC1101 SO is high-Z while CSn is high)
    WPUC   = 0b00000000;

    // Peripheral Pin Select. PPSLOCKED is clear after reset, so no unlock is needed.
    RC4PPS     = 0x07;                  // RC4 <- SCK1 output
    SSP1CLKPPS = 0x14;                  // SCK1 input <- RC4 (must match the output pin in host mode)
    RC5PPS     = 0x08;                  // RC5 <- SDO1 (MOSI)
    SSP1DATPPS = 0x04;                  // SDI1 (MISO) <- RA4
    RC1PPS     = 0x05;                  // RC1 <- TX1

    // Lock PPS. GIE is still clear here, as the sequence requires.
    // With PPS1WAY = ON this lasts until the next reset.
    PPSLOCK = 0x55;
    PPSLOCK = 0xAA;
    PPSLOCKbits.PPSLOCKED = 1;
}

void board_init(void) {
    clock_init();
    WDTCON = WDTCON_VALUE;

    // Battery insertion bounces: let the supply settle before touching the radio.
    // Pins are still at their reset state (inputs), so J3 is off. PWRT (64 ms) and
    // BOR (1.9 V) reset cleanly on any dropout before this point.
    for (uint8_t i = 0; i < 5; i++) {
        __delay_ms(50);                 // 5 x 50 ms = 250 ms
    }
    selftest_pins();                    // Before pins_init(): drives PORTC pins directly
    pins_init();
    log_init();
#if RF_LOG
    client_set_idle(log_idle);          // Keeps the log going out while the library waits
#endif
    spi_init();
}
