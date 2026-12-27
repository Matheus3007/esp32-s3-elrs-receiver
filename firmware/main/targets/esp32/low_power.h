// SPDX-License-Identifier: GPL-3.0-or-later
// Low power: which packets to receive and which to sleep through, and when to rest while searching. For 250 and 500 Hz.
// No hardware in here: also builds on a PC (tests/power_test.c). Explained in LOW_POWER.md.
//
// - Connected: 1 packet in `armed` (arm switch on) or 1 in `idle` (off). Which one moves on every 16 slots, so that every switch of the Wide mode comes by.
// - A missed packet, or a change of the arm switch: every packet, for a while. Misses that keep coming make that while longer, up to about 1 s.
// - Always received: the hop with the SYNC channel, and what a telemetry reply needs before it.
// - Searching: rests in between, but never for 5 minutes after a loss while armed.
//
// Core 0 plans (lp_plan), core 1 reports each result (lp_result). Each field has one writer, except full_until: see lp_full.
#pragma once
#include <stdbool.h>
#include <stdint.h>
#include "ota.h"

enum { LP_START = 64, LP_SWITCH = 16, LP_MIN = 8, LP_MAX = 256, LP_CALM = 64, LP_HOT = 85,           // slots; LP_HOT: C inside the chip
       LP_AWAKE_MS = 30000, LP_ON_MS = 15000, LP_OFF_MS = 15000, LP_LONG_MS = 30000, LP_LATER_MS = 120000, LP_MATCH_MS = 300000 };
typedef struct { uint8_t armed, idle, search, clock; } lp_cfg_t;      // armed, idle: 1, 2, 4 or 8. search: 1 rests. clock while waiting: 1 is 80 MHz, 2 is 40 (cpu_clock.h), 3 is 40 and the radio off (gen_rest.h)
#define LP_DEFAULTS {.armed = 8, .idle = 8, .search = 1, .clock = 0}
static inline bool lp_cfg_ok(const lp_cfg_t *c) {
    return (c->armed == 1 || c->armed == 2 || c->armed == 4 || c->armed == 8) && (c->idle == 1 || c->idle == 2 || c->idle == 4 || c->idle == 8) && c->search <= 1 && c->clock <= 3;
}
typedef struct {
    int every;              // receive one packet in this many
    int denom;              // telemetry ratio, 0: off
    int reply;              // we answer in the telemetry slots, and the last recording before is this many slots earlier. 0: no answers
    bool confirm;           // waiting for the packet that confirms our data (ExpressLRS 3.x: only every eighth one can)
    int hop;                // log2 of the slots per hop
    int32_t hop0;           // hop number at which the hop list starts: every 80th from there is the SYNC channel
} lp_in_t;
typedef struct {
    int32_t last; uint64_t skip; volatile bool fresh;                                  // core 0: last slot planned; one bit per slot (slot & 63): slept through on purpose
    unsigned saved;
    volatile int32_t full_until, sent, done; int64_t sent_at;                          // every packet before this slot; last slot recorded and last one decoded
    int penalty, calm; bool arm; volatile unsigned good, missed, boosts;               // core 1
} lp_t;
static lp_t lp = {.fresh = true, .penalty = LP_MIN};

// Slot numbers start again with a new lock, and a late result may still carry an old one: only a near future counts.
static inline bool lp_full(const lp_t *s, int32_t n) { const int32_t left = (int32_t)((uint32_t)s->full_until - (uint32_t)n); return left > 0 && left <= 1024; }
static inline bool lp_listens(int32_t n, int denom) { return denom && !(n & (denom - 1)); }           // the transmitter listens in this slot
static inline bool lp_pick(int32_t n, int every) { return (n & (every - 1)) == (n >> 4 & (every - 1)); }
static bool lp_want(const lp_t *s, const lp_in_t *in, int32_t n) {
    if (in->every <= 1 || lp_full(s, n) || (in->reply && in->denom && in->denom < 8)) return true;       // replies at 1:2 and 1:4 leave no room to sleep
    if (lp_listens(n, in->denom)) return false;
    // The core that sends must be awake just before a reply, so it records that packet. It is still being decoded then, and the reply needs one that is
    // at most 8 slots old.
    if (in->reply && (lp_listens(n + in->reply, in->denom) || (in->every > 4 && lp_listens(n + in->reply + 2, in->denom)))) return true;
    if (((n >> in->hop) - in->hop0) % 80 == 0) return true;
    if (in->confirm && ota_wide_switch((unsigned)n) == 7) return true;
    return lp_pick(n, in->every) || (lp_pick(n - 1, in->every) && lp_listens(n - 1, in->denom));
}
// The slot to record: n, or the next one that is wanted. Notes which slots were left out on purpose and which were only missed.
static int32_t lp_plan(lp_t *s, const lp_in_t *in, int32_t n) {
    if (s->fresh) { s->fresh = false; s->full_until = n + LP_START; s->last = n - 1; s->skip = 0; }
    int32_t m = n, k = s->last + 1; for (int i = 0; i < 16 && !lp_want(s, in, m); i++) m++;
    if (m - k > 63) k = m - 63;
    for (; k < m; k++) {
        const uint64_t bit = UINT64_C(1) << (k & 63); const bool saved = !lp_listens(k, in->denom) && (k >= n || !lp_want(s, in, k));
        if (saved) { s->skip |= bit; s->saved++; } else s->skip &= ~bit;
    }
    s->skip &= ~(UINT64_C(1) << (m & 63)); s->last = m; return m;
}
// Slots left out on purpose among the 63 before this one: they do not count against the link quality.
static bool lp_skipped(const lp_t *s, int32_t n) { return n <= s->last && s->last - n < 63 && (s->skip >> (n & 63) & 1); }
static int lp_saved(const lp_t *s, int32_t slot) { int c = 0; for (int32_t n = slot - 63; n < slot; n++) c += lp_skipped(s, n); return c; }
// Slots of the same 63 that were recorded, or should have been, and whose result is known.
static int lp_tried(const lp_t *s, int32_t slot, int denom) {
    int c = 0; for (int32_t n = slot - 63; n < slot; n++) c += n <= s->last && !lp_listens(n, denom) && !lp_skipped(s, n) && !(n == s->sent && n != s->done);
    return c;
}
static inline void lp_extend(lp_t *s, int32_t slot, int slots) { const int32_t to = slot + 1 + slots; if (!lp_full(s, to - 1)) s->full_until = to; }
static void lp_result(lp_t *s, int32_t slot, int denom, bool good, bool arm) {
    if (!lp_listens(slot, denom)) {
        if (good) { s->good++; if (++s->calm >= LP_CALM) { s->calm = 0; if (s->penalty > LP_MIN) s->penalty /= 2; } }
        else {
            s->missed++; s->calm = 0;
            const bool again = lp_full(s, slot); lp_extend(s, slot, s->penalty);
            if (!again) { s->boosts++; if (s->penalty < LP_MAX) s->penalty *= 2; }
        }
        if (good && arm != s->arm) { s->arm = arm; lp_extend(s, slot, LP_SWITCH); }        // arming takes three packets, disarming two: do not make them wait
    }
    s->done = slot;
}
// Is the last recording still being decoded? Then wait: if it is a miss, the very next packet is wanted. Gives up after 10 ms.
static inline bool lp_waiting(const lp_t *s, int64_t now) { return s->sent != s->done && now - s->sent_at < 10000; }

// Searching. since: how long already, ms. fighting: the link was lost while armed. The caller stops the clock of the rate
// scan meanwhile, so every packet rate still gets its full time.
static bool lp_search_rest(const lp_cfg_t *c, uint32_t since, bool fighting, bool hot) {
    if (!c->search || (fighting && since < LP_MATCH_MS)) return false;
    if (since < LP_AWAKE_MS) return hot && since >= LP_ON_MS;
    const uint32_t t = since - LP_AWAKE_MS, off = hot || since >= LP_LATER_MS ? LP_LONG_MS : LP_OFF_MS;
    return t % (off + LP_ON_MS) < off;
}
