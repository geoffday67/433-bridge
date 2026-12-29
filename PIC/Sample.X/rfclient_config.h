/*
 * rfclient_config.h - rfclient library settings for the sample client.
 * Defaults and the full list: ../template/rfclient_config.h.
 */
#ifndef RFCLIENT_CONFIG_H
#define RFCLIENT_CONFIG_H

// Radio client ID (rf-0a04 on the broker), unique on the radio network.
// 0x0A01 = On Air sign, 0x0A02 = RF test, 0x0A03 = On Air switch.
#define RF_CLIENT_ID            0x0A04

#define RF_LOG                  1       // Serial log helper (rflog.h) on TP1, 38400 8N1
#endif
