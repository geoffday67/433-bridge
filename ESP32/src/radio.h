/*
 * CC1101 radio (Ebyte E07-400M10S) on VSPI.
 *
 * Configuration is the Advent Lights one (Advent lights/E07/Radio.X/radio.c):
 * 433.92 MHz, GFSK, 250 kBaud, 127 kHz deviation, variable length up to 61 bytes,
 * CRC on, GDO2 asserted from sync word to end of packet. TX power +10 dBm, as the
 * Advent Lights modem. Bridge-only addition: after transmitting, the radio goes
 * straight to RX (MCSM1.TXOFF_MODE = RX), so it is listening for the reply at once.
 *
 * Link layer for the radio protocol (radio-protocol.md, "Radio link requirements"):
 * variable-length frames up to RADIO_MAX_FRAME bytes, hardware CRC (bad frames are
 * dropped), clear-channel assessment, and the long preamble that wakes a WOR client.
 * Between calls the radio is kept in RX.
 *
 * All functions are thread-safe (one recursive mutex) and may block for a few ms.
 * Don't call them from an ISR or from an MQTT handler.
 */
#pragma once

#include <Arduino.h>

// Wiring (see hardware-decisions.md). The DevKit's Dnn labels are GPIO numbers.
#define RADIO_PIN_SCK   18
#define RADIO_PIN_MISO  19      // CC1101 SO / GDO1
#define RADIO_PIN_MOSI  23
#define RADIO_PIN_CS    5       // 10k pull-up to 3V3
#define RADIO_PIN_GDO2  35      // Input-only, no internal pull
#define RADIO_PIN_GDO0  34      // Input-only, no internal pull

// CC1101 limit without gaps between bytes is 6.5 MHz for burst access (datasheet SPI
// timing table); ESP32 hardware SPI sends bytes back-to-back.
#define RADIO_SPI_HZ    5000000

// Largest frame payload: PKTLEN = 61, so length byte + 61 + 2 status bytes fill the
// 64-byte RX FIFO.
#define RADIO_MAX_FRAME 61

typedef enum {
  RADIO_OK = 0,
  RADIO_ERR_NO_RESPONSE,  // SO never went low with CSn low: no power, CSn or SO fault
  RADIO_ERR_ID,           // PARTNUM/VERSION wrong: not a CC1101, or SO stuck
  RADIO_ERR_SPI,          // Register write/read-back failed: SI, SO or SCK fault
  RADIO_ERR_CSN,          // A burst write did not end: CSn not reaching the radio
  RADIO_ERR_GDO,          // GDO2 (or GDO1 on SO) not seen at the ESP32
  RADIO_ERR_CONFIG,       // Configuration registers don't match: radio was reset
  RADIO_ERR_STATE,        // Radio in RX FIFO overflow or TX FIFO underflow
  RADIO_ERR_CHANNEL_BUSY, // Clear-channel assessment failed: nothing was sent
  RADIO_ERR_TX,           // Transmission did not start or finish
  RADIO_ERR_ARG,          // Frame empty or longer than RADIO_MAX_FRAME
} radio_err_t;

typedef struct {
  uint8_t len;                        // Payload bytes in data
  uint8_t data[RADIO_MAX_FRAME];
  int16_t rssi_dbm;
  uint8_t lqi;
} radio_frame_t;

typedef struct {
  radio_err_t err;
  uint8_t partnum;
  uint8_t version;
  uint8_t marcstate;      // CC1101_MARCSTATE bits 4:0
  uint8_t mismatches;     // Configuration registers that differ from the table
  uint8_t bad_addr;       // First mismatching register, and what it held
  uint8_t bad_expected;
  uint8_t bad_read;
} radio_health_t;

// Set up SPI and pins, run the wiring self-test, reset and configure the radio, and
// leave it in IDLE. Logs details of any failure. Call once before anything else.
radio_err_t radio_init();

// Non-intrusive check, suitable for calling periodically: the chip responds, its ID
// is right, the configuration is still loaded (a CC1101 brown-out or reset puts
// every register back to its default), PATABLE[0] is set and the state machine isn't
// stuck in a FIFO error. The radio's state is not changed. h may be NULL.
radio_err_t radio_health(radio_health_t *h);

// Flush the FIFOs and enter RX. The radio stays in RX between radio_receive() and
// radio_send() calls; this is only needed to start, or after radio_init().
void radio_listen();

// Wait up to timeout_ms for a frame with a good CRC. Returns true with the frame in
// *f, false on timeout or if what arrived was bad (CRC, length, FIFO overflow). The
// radio is back in RX on return.
bool radio_receive(radio_frame_t *f, uint32_t timeout_ms);

// Transmit one frame and return to RX.
//  wake_ms > 0: send preamble for wake_ms before the frame, to wake a WOR receiver.
//  cca: only transmit if the channel is clear (from RX, MCSM1.CCA_MODE = 3). Without
//       CCA the radio goes through IDLE and transmits regardless, e.g. for an ACK
//       straight after the peer's frame.
// Returns RADIO_OK, RADIO_ERR_CHANNEL_BUSY (nothing sent), RADIO_ERR_TX or RADIO_ERR_ARG.
// Blocks for the whole transmission, including any wake-up preamble.
radio_err_t radio_send(const uint8_t *data, uint8_t len, uint32_t wake_ms, bool cca);

const char *radio_err_str(radio_err_t err);
const char *radio_state_str(uint8_t marcstate);
