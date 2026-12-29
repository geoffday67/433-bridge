/*
 * rf_proto.h - 433 MHz radio protocol: frame layout and constants
 * (radio-protocol.md, decided 2026-11-29). Same names and values as the bridge's
 * ESP32/src/rf_proto.h.
 *
 * Internal to the library: applications use rfclient.h, whose API does not depend
 * on these values.
 *
 * Frame payload (the radio adds length and CRC), multi-byte fields big-endian:
 *   0  2  client ID (always the client end; 0x0000 and 0xFFFF reserved)
 *   2  1  type (bits 7-4) | flags (bits 3-0); flag bit 3 = DN (bridge -> client)
 *   3  1  sequence number (per client per direction); in an ACK, the seq acknowledged
 *   4  ..  body
 */
#ifndef RF_PROTO_H
#define RF_PROTO_H

#define RF_PROTO_VERSION    1
#define RF_MAX_FRAME        61          // CC1101 PKTLEN; same on every node of the network
#define RF_HDR_LEN          4
#define RF_MAX_STR          (RF_MAX_FRAME - RF_HDR_LEN - 1)     // Topic, filter or payload: 56

// Types (bits 7-4 of byte 2)
#define RF_HELLO            0           // up:   ver (1), wake_ms (2)
#define RF_TOPIC            1           // up:   idx (1), topic
#define RF_SUB              2           // up:   idx (1), filter
#define RF_UNSUB            3           // up:   idx (1)
#define RF_PUB              4           // both: idx (1), payload
#define RF_PING             5           // up
#define RF_ACK              6           // both: status (1)
#define RF_WAKE             7           // down: reserved

// Flags (bits 3-0 of byte 2)
#define RF_F_DN             0x08        // Bridge -> client
#define RF_F_RETAIN         0x01        // PUB up: publish retained
#define RF_F_RETAINED       0x01        // PUB down: broker delivered it as a retained message
#define RF_F_TRUNC          0x02        // PUB down: payload truncated to RF_MAX_STR
#define RF_F_MORE           0x04        // PUB down: more messages follow; stay in RX
#define RF_F_PENDING        0x04        // ACK down: messages are waiting; stay in RX

// ACK status
#define RF_ST_OK                0
#define RF_ST_UNKNOWN_CLIENT    1
#define RF_ST_UNKNOWN_IDX       2
#define RF_ST_REJECTED          3
#define RF_ST_BUSY              4

#endif
