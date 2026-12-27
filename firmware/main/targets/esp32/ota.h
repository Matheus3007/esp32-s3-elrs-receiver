// SPDX-License-Identifier: GPL-3.0-or-later
// What differs over the air between ExpressLRS 3.x and 4.x, for the 8-byte LoRa packets. Also builds on a PC (tests/ota3/).
//
//                      3.x (checked against 3.5.5)                      4.x
// checksum start       ((UID4<<8)|UID5) ^ 3                             ... ^ 0x0400
// slot number in it    only its place in the hop, only in channel       all 8 bits, all but SYNC packets
//                      packets, only in Wide mode
// SYNC channel         41                                               40
// SYNC contents        rate index and mode in byte 3, UID3 in byte 4    rate code in byte 3, mode in byte 4
// replies              type 3, kind in the low two bits of byte 1       types 0 and 1
// Wide switches        7 bits, unless the telemetry ratio is 1:2 or 1:4 always 6 bits
//
// So a 3.x packet does not prove its slot number, and only a SYNC packet can start a lock.
#pragma once
#include <stdbool.h>
#include <stdint.h>
static uint8_t ota_ver = 3;             // 3 or 4: TXVER, stored
static uint8_t ota_u3;                  // UID byte 3
static bool ota_seven;                  // the switch in a Wide packet has 7 bits, and only every eighth packet confirms our data

static inline unsigned ota_base16(unsigned u4, unsigned u5) { return ((u4 << 8) | u5) ^ (ota_ver >= 4 ? 0x0400u : 3u); }
static inline uint32_t ota_seed(unsigned u2, unsigned u3, unsigned u4, unsigned u5) { return ((uint32_t)u2 << 24) | ((uint32_t)u3 << 16) | ((uint32_t)u4 << 8) | (uint8_t)(u5 ^ ota_ver); }
static inline int ota_sync_channel(void) { return ota_ver >= 4 ? 40 : 41; }

// Start value that the checksum of a packet must have. 3.x writes (slot % slots per hop) + 1 into the top six bits of byte 0 while it calculates; the
// checksum's first step XORs byte 0 with bits 6 to 13 of the start value, so that is the same as adding it 8 bits up. hop: log2 of the slots per hop.
static inline unsigned ota_init(unsigned base, unsigned type, int32_t slot, bool hybrid, int hop) {
    if (type == 2) return base;
    if (ota_ver >= 4) return base ^ ((unsigned)slot & 255u);
    return type == 0 && !hybrid ? base ^ ((((unsigned)slot & ((1u << hop) - 1u)) + 1u) << 8) : base;
}
// Does a packet with this start value fit? expect: ota_init() for a channel packet in this slot. full: SYNC packets need the whole start value.
static inline bool ota_fits(unsigned byte0, int init, unsigned expect, unsigned base, bool full) {
    const unsigned type = byte0 & 3;
    if (init < 0) return false;
    if (ota_ver < 4) return type != 3 && init == (int)(type == 0 ? expect : base);
    return init == (int)expect || (type == 2 && (full ? init == (int)base : (unsigned)(init >> 8) == (base >> 8 & 0x3f)));
}
// 3.x, before the lock: a channel or data packet of our transmitter, in any slot? It keeps the timing alive until a SYNC packet comes.
static inline bool ota_ours(unsigned byte0, int init, unsigned base) {
    const unsigned type = byte0 & 3, x = (unsigned)init ^ base;
    return init >= 0 && ((type < 2 && !x) || (type == 0 && !(x & 0xff) && x >> 8 >= 1 && x >> 8 <= 4));
}

typedef struct { uint8_t index, nonce; int code; bool hybrid, mavlink, plain, uid; uint8_t uid5; unsigned ratio; } ota_sync_t;       // ratio: 0 off, else 1:ratio. code: as in rates.h, 0 unknown
static inline int ota3_rate(unsigned index) { return index == 4 ? 29 : index == 6 ? 27 : index == 7 ? 24 : index == 9 ? 21 : 0; }      // 2.4 GHz: 500, 250, 150, 50 Hz
static inline ota_sync_t ota_sync(const uint8_t p[8], uint8_t u4) {
    ota_sync_t s = {.index = p[1], .nonce = p[2], .uid5 = p[6], .plain = true};
    const unsigned mode = ota_ver >= 4 ? p[4] : p[3], ratio = mode >> 1 & 7;
    s.hybrid = mode & 1; s.ratio = ratio ? 256u >> ratio : 0;
    if (ota_ver >= 4) { s.code = p[3]; s.uid = p[5] == u4; s.plain = !(p[4] & 0x50); s.mavlink = (p[4] & 0x20) != 0; }     // plain: no Gemini
    else { s.code = ota3_rate(p[3] >> 4); s.uid = p[4] == ota_u3 && p[5] == u4; }
    return s;
}
static inline bool ota_seven_bits(bool hybrid, unsigned ratio) { return ota_ver < 4 && !hybrid && !(ratio > 1 && ratio < 8); }
static inline int ota_wide_switch(unsigned slot) { return (int)(((slot & 7) + (slot >> 3 & 1)) & 7); }       // 7: power and confirmation
