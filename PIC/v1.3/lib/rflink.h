/*
 * rflink.h - CC1101 radio link for the bridge protocol client.
 *
 * Provides what radio-protocol.md asks of a radio driver: variable-length frames
 * with CRC checking, wake-on-radio listening, and clear-channel assessment before
 * transmitting. Knows nothing about the frame contents.
 *
 * Two radio modes:
 *   WOR     link_sleep_listen(): the CC1101 polls every RF_WAKE_MS on its own while the
 *           PIC sleeps; the end of a received packet (GDO2 falling) wakes the PIC
 *           through IOC, with the radio left in IDLE. Read it with link_read().
 *   Active  link_send() and link_receive(): RX has no timeout, and the radio returns
 *           to RX after every packet sent or received, so a reply that follows
 *           straight after is not missed.
 */
#ifndef RFLINK_H
#define RFLINK_H

#include <stdint.h>

// link_send() results
#define LINK_OK         0       // Sent; radio now in RX
#define LINK_BUSY       1       // Channel not clear (CCA); nothing sent, radio IDLE
#define LINK_ERROR      2       // Radio did not finish the packet; radio IDLE

// Received packet: link_rx[0] = length, then the frame, then RSSI and LQI/CRC.
extern uint8_t link_rx[64];
#define LINK_FRAME      (link_rx + 1)
extern int16_t link_rssi_dbm;   // RSSI of the last frame read

uint8_t  link_init(void);       // Reset and configure the CC1101; returns the number of readback errors (0xFF: no response)
uint8_t  link_check(void);      // 1 if the CC1101 still holds its configuration (radio left IDLE)
void     link_calibrate(void);  // Calibrate the synthesizer (radio left IDLE)
void     link_idle(void);
void     link_sleep_listen(void);   // Enter WOR; clears the GDO2 IOC flag
uint8_t  link_send(const uint8_t *frame, uint8_t len);
uint8_t  link_read(void);       // Read a complete packet from the RX FIFO; returns the frame length, 0 if none or bad
uint8_t  link_receive(uint16_t timeout_ms);    // Listen (active RX) for up to timeout_ms; returns the frame length or 0
uint16_t link_noise(void);      // RSSI noise, for a random seed (radio left IDLE)

#endif
