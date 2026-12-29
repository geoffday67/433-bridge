/*
 * rfclient_cfg.h - Library settings: the project's rfclient_config.h, then defaults
 * for anything it leaves out. Every library and board source includes this.
 *
 * The project folder must be on the include path so that "rfclient_config.h" is
 * found (see README.md). template/rfclient_config.h lists every setting.
 */
#ifndef RFCLIENT_CFG_H
#define RFCLIENT_CFG_H

#include "rfclient_config.h"

// ---------------------------------------------------------------------------
// Required
// ---------------------------------------------------------------------------

#ifndef RF_CLIENT_ID
#error "rfclient_config.h must define RF_CLIENT_ID"
#endif
#if RF_CLIENT_ID == 0x0000 || RF_CLIENT_ID == 0xFFFF
#error "RF_CLIENT_ID 0x0000 and 0xFFFF are reserved"
#endif

// ---------------------------------------------------------------------------
// Optional, with defaults (radio-protocol.md initial values)
// ---------------------------------------------------------------------------

#ifndef RF_WAKE_MS
#define RF_WAKE_MS          250     // WOR interval, sent in HELLO; bridge wake-up = this + 50 ms.
                                    // 0 = publish only, never listens (client_sleep())
#endif
#ifndef RF_PUB_TOPICS
#define RF_PUB_TOPICS       4       // Publish topics remembered, 1..16 (the bridge's limit per client)
#endif
#if RF_PUB_TOPICS < 1 || RF_PUB_TOPICS > 16
#error "RF_PUB_TOPICS out of range (1..16)"
#endif
#ifndef RF_PING_INTERVAL_S
#define RF_PING_INTERVAL_S  60      // Keep-alive PING, registration retry and radio check; 1..270 s
#endif
#ifndef RF_ACK_WAIT_MS
#define RF_ACK_WAIT_MS      10      // Wait for the bridge's ACK after an uplink
#endif
#ifndef RF_FOLLOW_RX_MS
#define RF_FOLLOW_RX_MS     20      // Stay in RX after PENDING or MORE
#endif
#ifndef RF_UPLINK_ATTEMPTS
#define RF_UPLINK_ATTEMPTS  3       // Uplink tries, CCA before each
#endif
#ifndef RF_BACKOFF_MIN_MS
#define RF_BACKOFF_MIN_MS   350     // Random back-off between uplink tries
#endif
#ifndef RF_BACKOFF_MAX_MS
#define RF_BACKOFF_MAX_MS   700
#endif
#ifndef RF_ACK_TX_TRIES
#define RF_ACK_TX_TRIES     3       // Tries to send our ACK if the channel is busy
#endif
#ifndef RF_CCA_SETTLE_US
#define RF_CCA_SETTLE_US    500     // Time in RX before STX so that RSSI (CCA) is valid
#endif
#ifndef RF_TX_PA
#define RF_TX_PA            0xC0    // CC1101 PATABLE[0]: 0xC0 = +10 dBm, 0x60 = 0 dBm (434 MHz)
#endif
#ifndef RF_LOG
#define RF_LOG              1       // 1 = build the rflog serial helper (rflog.h) for the application; 0 = no UART code
#endif
#ifndef RF_LOG_LIBRARY
#define RF_LOG_LIBRARY      1       // 1 = build the library's messages, silent until client_set_log(); 0 = leave them out
#endif
#ifndef RF_LOG_OTHER_FRAMES
#define RF_LOG_OTHER_FRAMES 0       // 1 = also log frames heard for other clients (with client_set_log())
#endif

#endif
