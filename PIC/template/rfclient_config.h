/*
 * rfclient_config.h - Per-project settings for the rfclient library.
 *
 * Copy this file into the client project folder (it is found through the "." entry
 * on the project's include path). Only RF_CLIENT_ID is required; anything else left
 * out takes the library default (lib/rfclient_cfg.h).
 */
#ifndef RFCLIENT_CONFIG_H
#define RFCLIENT_CONFIG_H

// Radio client ID, unique on the radio network. The bridge connects to the broker
// as "rf-" + this ID in hex (e.g. rf-0a01). 0x0000 and 0xFFFF are reserved.
#define RF_CLIENT_ID            0x0000

// Optional (defaults shown):
// #define RF_PUB_TOPICS        4       // Publish topics remembered, 1..16
// #define RF_ACK_WAIT_MS       10      // 1..1800
// #define RF_UPLINK_ATTEMPTS   3
// #define RF_BACKOFF_MIN_MS    350
// #define RF_BACKOFF_MAX_MS    700     // Up to 1800
// #define RF_CCA_SETTLE_US     500
// #define RF_TX_PA             0xC0    // +10 dBm; 0x60 = 0 dBm
// #define RF_LOG               1       // Serial log helper for the application (rflog.h); 0 = no UART code
// #define RF_LOG_LIBRARY       0       // 1 = build the library's messages for client_set_log(), for debugging (about 1000 words of flash)
// #define RF_LOG_OTHER_FRAMES  0       // 1 = log frames for other clients too (needs RF_LOG_LIBRARY = 1)

// Board options (boards/advent_rx):
// #define BOARD_SELFTEST       0       // 1 = build the solder-joint self-test (about 1650 words of flash)
// #define BOARD_SELFTEST_FLASH 1       // With BOARD_SELFTEST = 1: flash J3 at the end of selftest_run()

#endif
