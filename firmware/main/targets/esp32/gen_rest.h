// SPDX-License-Identifier: GPL-3.0-or-later
// The whole radio off between two packets, its frequency generator too (RBLOW, fourth number 3). When is it allowed? No hardware in here (tests/gen_test.c);
// the switching is in low_power_io.h. Explained in LOW_POWER.md.
//
// Nobody has published how long the radio takes to come back, so it is measured each time and the next start is planned from that. Nor is it known that it
// always comes back well: the first GEN_TRIAL times must happen with the arm switch off, and only then it is used while armed.
// 8 lost first packets in a row end it. So does a steady loss of more than 1 in 11: a lost one counts 10, a good one takes 1 back. That limit is high,
// so that bad luck with 1 in 20 lost for other reasons does not reach it.
#pragma once
#include <stdbool.h>
#include <stdint.h>
enum { GEN_TRIAL = 64, GEN_ROW = 8, GEN_LIMIT = 200, GEN_MIN_OFF = 2000, GEN_FIRST = 6000 };         // us
typedef struct { int wake, score, row, uses; bool ended; } gen_t;                           // wake: us the radio needs, slowly forgetting
#define GEN_START {.wake = GEN_FIRST}
static inline int gen_lead(const gen_t *g) { return g->wake + g->wake / 8 + 200; }
// left: us until the receiver must be ready. How long may the radio be off? 0: leave it on.
static int gen_off_time(const gen_t *g, bool armed, int64_t left) {
    if (g->ended || (armed && g->uses < GEN_TRIAL)) return 0;
    const int64_t off = left - gen_lead(g); return off >= GEN_MIN_OFF && off < 1000000 ? (int)off : 0;
}
static void gen_woke(gen_t *g, int took) { g->wake = took > g->wake ? took : g->wake - (g->wake - took) / 32; }
// The first packet after it. Returns true when this ends the mode.
static bool gen_result(gen_t *g, bool good) {
    if (g->ended) return false;
    if (good) { g->row = 0; if (g->score) g->score--; if (g->uses < GEN_TRIAL) g->uses++; } else { g->score += 10; g->row++; }
    return g->ended = g->row >= GEN_ROW || g->score >= GEN_LIMIT;
}
static inline bool gen_trial(const gen_t *g) { return g->uses < GEN_TRIAL; }
