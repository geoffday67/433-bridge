/*
 * 433 MHz radio protocol: frame layout and constants (radio-protocol.md, decided
 * 2026-11-29). Shared knowledge between the bridge and its radio clients.
 *
 * Frame payload (the radio adds length and CRC), multi-byte fields big-endian:
 *   0  2  client ID (always the client end; 0x0000 and 0xFFFF reserved)
 *   2  1  type (bits 7-4) | flags (bits 3-0); flag bit 3 = DN (bridge -> client)
 *   3  1  sequence number (per client per direction); in an ACK, the seq acknowledged
 *   4  …  body
 */
#pragma once

#include <stdint.h>

#include "radio.h"

#define RF_PROTO_VERSION    1
#define RF_MAX_FRAME        RADIO_MAX_FRAME     // 61 on the CC1101
#define RF_HDR_LEN          4
#define RF_MAX_STR          (RF_MAX_FRAME - RF_HDR_LEN - 1)  // Topic, filter or payload: 56

#define RF_ID_RESERVED_LO   0x0000
#define RF_ID_RESERVED_HI   0xFFFF

// Types (bits 7-4 of byte 2)
#define RF_HELLO    0       // ↑ ver (1), wake_ms (2)
#define RF_TOPIC    1       // ↑ idx (1), topic
#define RF_SUB      2       // ↑ idx (1), filter
#define RF_UNSUB    3       // ↑ idx (1)
#define RF_PUB      4       // ↑↓ idx (1), payload
#define RF_PING     5       // ↑
#define RF_ACK      6       // ↑↓ status (1)
#define RF_WAKE     7       // ↓ reserved

// Flags (bits 3-0 of byte 2)
#define RF_F_DN         0x08    // Bridge -> client
#define RF_F_RETAIN     0x01    // PUB ↑: publish retained
#define RF_F_RETAINED   0x01    // PUB ↓: broker delivered it as a retained message
#define RF_F_TRUNC      0x02    // PUB ↓: payload truncated to RF_MAX_STR
#define RF_F_MORE       0x04    // PUB ↓: more messages follow; stay in RX
#define RF_F_PENDING    0x04    // ACK ↓: messages are waiting; stay in RX

// ACK status
#define RF_ST_OK                0
#define RF_ST_UNKNOWN_CLIENT    1
#define RF_ST_UNKNOWN_IDX       2
#define RF_ST_REJECTED          3
#define RF_ST_BUSY              4

// Initial timings (radio-protocol.md; to tune on hardware)
#define RF_ACK_WAIT_MS          10      // Bridge waits for the client's ACK
#define RF_WAKE_EXTRA_MS        50      // Wake-up lasts wake_ms + this
#define RF_DN_ATTEMPTS          3       // Downlink attempts, each with a wake-up

static inline uint8_t rf_type(const uint8_t *f) { return f[2] >> 4; }
static inline uint8_t rf_flags(const uint8_t *f) { return f[2] & 0x0F; }
static inline uint16_t rf_id(const uint8_t *f) { return (uint16_t)((f[0] << 8) | f[1]); }

static inline void rf_header(uint8_t *f, uint16_t id, uint8_t type, uint8_t flags, uint8_t seq) {
  f[0] = (uint8_t)(id >> 8);
  f[1] = (uint8_t)id;
  f[2] = (uint8_t)((type << 4) | (flags & 0x0F));
  f[3] = seq;
}
