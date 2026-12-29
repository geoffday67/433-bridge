/*
 * rflink.c - CC1101 radio link for the bridge protocol client: wake-on-radio
 * listening, receive with timeout, and transmit with clear-channel assessment.
 *
 * WOR settings are those of Advent lights rx_main.c (measured 86 uA average with
 * MCSM2 = 0x0D, 250 ms interval).
 */

#include "board.h"
#include "rfclient_cfg.h"
#include "liblog.h"
#include "cc1101.h"
#include "rf_proto.h"
#include "rflink.h"

// WOR poll interval. t_EVENT0 = 750 / f_xosc * EVENT0 * 2^(5 * WOR_RES)
// (AN047 Equation 1). With WOR_RES = 0 and RF_WAKE_MS = 250: EVENT0 = 8667, 250.0 ms.
#define EVENT0      ((uint16_t)(((uint32_t)RF_WAKE_MS * 26000UL + 375UL) / 750UL))

// WORCTRL.EVENT1: delay from Event 0 (crystal start) to Event 1 (RX strobe).
// 3 = 346 us. CC1101 errata: tEvent1 must exceed max crystal start-up + PO_TIMEOUT.
#define WOR_EVENT1  3

// MCSM2 and MCSM1 differ between the two modes, so they are rewritten (in IDLE)
// whenever the mode changes.
//   WOR:    MCSM2 = 0x0D  RX_TIME_QUAL = 1, RX_TIME = 5 (~0.98 ms): each wake stays in
//                         RX only if a preamble or sync word is found.
//           MCSM1 = 0x30  CCA_MODE = 11, RXOFF_MODE = IDLE, TXOFF_MODE = IDLE
//                         (as on the trees: radio IDLE when the PIC reads the packet).
//   Active: MCSM2 = 0x07  RX_TIME = 7: no sync-word timeout in RX.
//           MCSM1 = 0x3F  CCA_MODE = 11 (RSSI below threshold and not receiving),
//                         RXOFF_MODE = RX, TXOFF_MODE = RX.
#define MCSM2_WOR       0x0D
#define MCSM1_WOR       0x30
#define MCSM2_ACTIVE    0x07
#define MCSM1_ACTIVE    0x3F

// Client settings, written on top of radio_configure()'s shared ones.
static const uint8_t link_config[][2] = {
    // PQT = 2 (threshold 8), CRC_AUTOFLUSH = 0, APPEND_STATUS = 1, no address check.
    { CC1101_PKTCTRL1, 0x44 },
    { CC1101_MCSM2,    MCSM2_WOR },
    { CC1101_MCSM1,    MCSM1_WOR },
    // FS_AUTOCAL = 11: calibrate every 4th automatic RX/TX -> IDLE, not on every
    // IDLE -> RX (calibration was ~60 % of each WOR wake's charge). PO_TIMEOUT = 10.
    { CC1101_MCSM0,    0x38 },
    { CC1101_WOREVT1,  (uint8_t)(EVENT0 >> 8) },
    { CC1101_WOREVT0,  (uint8_t)(EVENT0 & 0xFF) },
    // RC_PD = 0 (RC oscillator on), EVENT1 = WOR_EVENT1, RC_CAL = 1, WOR_RES = 0.
    { CC1101_WORCTRL,  (uint8_t)((WOR_EVENT1 << 4) | 0x08) },
};

uint8_t link_rx[64];
int16_t link_rssi_dbm;

static uint8_t active_mode;             // 1: MCSM1/2 hold the active values
static uint8_t in_rx;                   // 1: radio is in active RX with an empty or valid FIFO

static void set_mode(uint8_t active) {  // Radio must be in IDLE
    if (active_mode == active) {
        return;
    }
    radio_write_reg(CC1101_MCSM2, active ? MCSM2_ACTIVE : MCSM2_WOR);
    radio_write_reg(CC1101_MCSM1, active ? MCSM1_ACTIVE : MCSM1_WOR);
    active_mode = active;
}

void link_idle(void) {
    radio_strobe(CC1101_SIDLE);         // Also wakes the radio from SLEEP/WOR (CSn low)
    radio_wait_state(STATE_IDLE);
    in_rx = 0;
}

// IDLE, empty RX FIFO, then active RX.
static void restart_rx(void) {
    link_idle();
    set_mode(1);
    radio_strobe(CC1101_SFRX);
    radio_strobe(CC1101_SRX);
    in_rx = 1;
}

void link_calibrate(void) {
    link_idle();
    radio_strobe(CC1101_SCAL);          // Allowed from IDLE without manual-cal mode
    radio_wait_state(STATE_IDLE);
}

uint8_t link_init(void) {
    in_rx = 0;
    if (!radio_reset()) {
        return 0xFF;
    }
    uint8_t errors = radio_configure();
    for (uint8_t i = 0; i < sizeof link_config / sizeof link_config[0]; i++) {
        radio_write_reg(link_config[i][0], link_config[i][1]);
    }
    for (uint8_t i = 0; i < sizeof link_config / sizeof link_config[0]; i++) {
        uint8_t v = radio_read_reg(link_config[i][0]);
        if (v != link_config[i][1]) {
            errors++;
            lib_log_puts("  reg ");
            lib_log_puthex(link_config[i][0]);
            lib_log_puts(" wrote ");
            lib_log_puthex(link_config[i][1]);
            lib_log_puts(" read ");
            lib_log_puthex(v);
            lib_log_puts("\r\n");
        }
    }
    active_mode = 0;

    // With FS_AUTOCAL = 11 the radio only calibrates after RX/TX, so calibrate once
    // now; otherwise the first wakes would use the uncalibrated preset FSCAL values.
    link_calibrate();
    return errors;
}

// A reset (e.g. by a supply dip) puts PKTCTRL0 back to 0x45 and PKTCTRL1 to 0x04.
uint8_t link_check(void) {
    link_idle();
    return radio_read_reg(CC1101_PKTCTRL0) == 0x05 && radio_read_reg(CC1101_PKTCTRL1) == 0x44;
}

void link_sleep_listen(void) {
    link_idle();
    set_mode(0);
    radio_strobe(CC1101_SFRX);
    GDO2_IOC_FLAG = 0;
    radio_strobe(CC1101_SWORRST);
    radio_strobe(CC1101_SWOR);          // Radio sleeps between polls once CSn goes high
}

// Transmit one frame after clear-channel assessment. In active mode the CC1101 only
// leaves RX for TX on STX if RSSI is below the carrier-sense threshold and no packet
// is being received (MCSM1.CCA_MODE = 11, datasheet Section 15.4); otherwise it
// stays in RX.
uint8_t link_send(const uint8_t *frame, uint8_t len) {
    link_idle();
    set_mode(1);
    radio_strobe(CC1101_SFRX);
    radio_strobe(CC1101_SFTX);

    // Length byte, then the frame, in one burst.
    RADIO_CS = 0;
    radio_wait_ready();
    spi_xfer(CC1101_TXFIFO | CC1101_BURST);
    spi_xfer(len);
    for (uint8_t i = 0; i < len; i++) {
        spi_xfer(frame[i]);
    }
    RADIO_CS = 1;

    radio_strobe(CC1101_SRX);
    __delay_us(RF_CCA_SETTLE_US);          // RX settled and RSSI valid
    radio_strobe(CC1101_STX);

    uint8_t s = 0;
    for (uint8_t i = 0; i < 20; i++) {  // >= 200 us; RX -> TX takes tens of us
        s = radio_strobe(CC1101_SNOP) & STATE_MASK;
        if (s == STATE_TX) {
            break;
        }
        __delay_us(10);
    }
    if (s != STATE_TX) {                // Still in RX: channel busy
        link_idle();
        radio_strobe(CC1101_SFTX);
        return LINK_BUSY;
    }

    // TXOFF_MODE = RX: the radio goes to RX at the end of the packet. A full frame
    // takes about 2.3 ms; allow over 10 ms.
    for (uint16_t i = 0; i < 1000; i++) {
        s = radio_strobe(CC1101_SNOP) & STATE_MASK;
        if (s == STATE_RX) {
            in_rx = 1;
            return LINK_OK;
        }
        if (s == STATE_TXFIFO_UFLOW) {
            break;
        }
        __delay_us(10);
    }
    link_idle();
    radio_strobe(CC1101_SFTX);
    return LINK_ERROR;
}

// RXBYTES can be misread if the radio updates it during the SPI read, so read
// until two reads agree (CC1101 datasheet Section 10.3).
static uint8_t rx_bytes(void) {
    uint8_t a, b = radio_read_status(CC1101_RXBYTES);
    do {
        a = b;
        b = radio_read_status(CC1101_RXBYTES);
    } while (a != b);
    return a;
}

// Read one complete packet (GDO2 has fallen). In active mode the radio is back in RX
// and the start of a following packet may already be in the FIFO behind this one,
// so only this packet's bytes are read. A bad packet empties the FIFO and, in
// active mode, restarts RX.
static void drop_fifo(void) {
    if (in_rx) {
        restart_rx();
    } else {
        link_idle();
        radio_strobe(CC1101_SFRX);
    }
}

uint8_t link_read(void) {
    uint8_t n = rx_bytes();
    if (n & 0x80) {
        lib_log_puts("RX: FIFO overflow\r\n");
        drop_fifo();
        return 0;
    }
    if (n < 4) {                        // Length + at least 1 byte + 2 status bytes
        if (n) {
            lib_log_puts("RX: runt\r\n");
            drop_fifo();
        }
        return 0;                       // Empty: e.g. a WOR wake without a packet
    }

    radio_read_burst(CC1101_RXFIFO, link_rx, 1);
    uint8_t len = link_rx[0];
    if (len == 0 || len > RF_MAX_FRAME || (uint16_t)len + 3 > n) {
        lib_log_puts("RX: length ");
        lib_log_putdec(len);
        lib_log_puts(" with ");
        lib_log_putdec(n);
        lib_log_puts(" bytes in FIFO\r\n");
        drop_fifo();
        return 0;
    }
    radio_read_burst(CC1101_RXFIFO, link_rx + 1, len + 2);

    // RSSI is two's complement in 0.5 dB steps; RSSI_offset = 74 dB at 433 MHz
    // (datasheet Section 17.3, Table 31).
    link_rssi_dbm = (int16_t)(int8_t)link_rx[len + 1] / 2 - 74;
    if (!(link_rx[len + 2] & 0x80)) {
        lib_log_puts("RX: CRC fail\r\n");
        return 0;                       // Packet consumed; FIFO still in step
    }
    return len;
}

// Wait up to timeout_ms for a good packet. Bad packets are dropped and listening
// continues. A packet that has started (sync word seen) when time runs out is
// still received.
uint8_t link_receive(uint16_t timeout_ms) {
    if (!in_rx) {
        restart_rx();
    } else if (!RADIO_GDO2) {
        // A complete packet may have arrived while the caller was busy with the
        // previous one. GDO2 still low after reading RXBYTES means no new packet
        // started meanwhile, so the bytes counted are whole packets.
        uint8_t n = rx_bytes();
        if (n && !RADIO_GDO2) {
            uint8_t len = link_read();
            if (len) {
                return len;
            }
            if (!in_rx) {
                restart_rx();
            }
        }
    }

    uint16_t steps = timeout_ms * 20;   // ~50 us per step, longer with an idle callback
    while (1) {
        while (!RADIO_GDO2) {
            if (steps == 0) {
                return 0;
            }
            steps--;
            lib_idle();
            __delay_us(40);
        }

        // Sync word seen: wait for the end of the packet (a full frame is ~2.3 ms).
        uint8_t t = 100;
        while (RADIO_GDO2 && --t) {
            __delay_us(50);
        }
        steps = steps > 50 ? steps - 50 : 0;
        if (RADIO_GDO2) {
            restart_rx();               // Should not happen: GDO2 stuck high
            continue;
        }

        uint8_t len = link_read();
        if (len) {
            return len;
        }
        if (!in_rx) {
            restart_rx();
        }
    }
}

uint16_t link_noise(void) {
    restart_rx();
    __delay_ms(1);
    uint16_t v = 0;
    for (uint8_t i = 0; i < 16; i++) {
        v = (uint16_t)((v << 3) | (v >> 13)) ^ radio_read_status(CC1101_RSSI);
        __delay_us(150);
    }
    link_idle();
    return v;
}
