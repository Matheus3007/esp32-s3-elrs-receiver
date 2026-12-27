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
typedef struct { int wake, score, row, uses; float mean; bool ended, known; } gen_t;        // wake: us the radio needs, the longest, slowly forgetting; mean: usually
#define GEN_START {.wake = GEN_FIRST}
static inline int gen_lead(const gen_t *g) { return g->wake + g->wake / 8 + 200; }
// left: us until the receiver must be ready. How long may the radio be off? 0: leave it on.
static inline int gen_off_time(const gen_t *g, bool armed, int64_t left) {
    if (g->ended || (armed && g->uses < GEN_TRIAL)) return 0;
    const int64_t off = left - gen_lead(g); return off >= GEN_MIN_OFF && off < 1000000 ? (int)off : 0;
}
static inline void gen_woke(gen_t *g, int took) { if (!g->known) { g->known = true; g->wake = took; g->mean = took; } g->mean += (took - g->mean) / 64; g->wake = took > g->wake ? took : g->wake - (g->wake - took) / 32; }
// The first packet after it. Returns true when this ends the mode.
static inline bool gen_result(gen_t *g, bool good) {
    if (g->ended) return false;
    if (good) { g->row = 0; if (g->score) g->score--; if (g->uses < GEN_TRIAL) g->uses++; } else { g->score += 10; g->row++; }
    return g->ended = g->row >= GEN_ROW || g->score >= GEN_LIMIT;
}
static inline bool gen_trial(const gen_t *g) { return g->uses < GEN_TRIAL; }

// Is it cooler at all? Coming back costs current: about 110 mA for as long as it takes. If the frequency generator draws too little to pay for that, the mode makes the chip
// hotter, and nobody knows what it draws. So the board measures it, not armed: 16 minutes on, then off, on, off, on for 8 minutes each. The end of each time off is
// compared with the ends of the times on before and after it, which cancels a steady drift. The sensor gives whole degrees, so an average can be wrong by half a degree
// and a difference by one: only more than one degree, both times, counts as cooler.
enum { MET_S = 480, MET_LAST = 60 };                                                    // seconds
typedef struct { int phase, t, n, sum; float end[5]; } meter_t;                         // the radio is switched off between packets in phases 1 and 3
static inline bool met_off(const meter_t *m) { return m->phase & 1; }
static inline int met_percent(const meter_t *m) { return (m->phase ? (m->phase + 1) * MET_S + m->t : m->t) * 100 / (6 * MET_S); }
// Every few seconds: the temperature, and the seconds since the last call. Returns 1: cooler, -1: not cooler, 0: not known yet.
static inline int met_step(meter_t *m, int temp, int dt) {
    const int length = m->phase ? MET_S : 2 * MET_S; m->t += dt;
    if (m->t > length - MET_LAST) { m->sum += temp; m->n++; }
    if (m->t < length) return 0;
    m->end[m->phase] = m->n ? (float)m->sum / m->n : 0; m->t = m->n = m->sum = 0; const int p = m->phase++;
    if (p == 0 || p & 1) return 0;
    if ((m->end[p - 2] + m->end[p]) / 2 - m->end[p - 1] <= 1.01f) return -1;
    return p == 4;
}
// What was found, stored on the board. It also holds where the pauses are longer: fewer packets, fewer replies. And the radio must not have become slower.
typedef struct { uint8_t result, every, denom, spare; uint16_t hz; int32_t wake; } met_result_t;         // result: 1 cooler, 2 not
static inline int met_replies(int denom) { return denom ? denom : 255; }
static inline bool met_holds(const met_result_t *r, int every, int denom, int hz, const gen_t *g) {
    return r->result == 1 && every >= r->every && met_replies(denom) >= met_replies(r->denom) && hz == r->hz && (gen_trial(g) || g->mean <= r->wake * 1.25f);
}
