// SPDX-License-Identifier: GPL-3.0-or-later
// How cool can the ESP32-S3 get with code alone, and what does each step cost in reaction time? Explained in LOW_POWER.md.
//
// Which packets are received comes from the real planner (low_power.h). Currents come from the ESP32-S3 datasheet v2.2, tables 5-7 and 5-9.
// What is not known (how long decoding takes, what stays on between packets, the room, ...) is drawn at random from a wide range, SAMPLES times. Draws that do
// not agree with villimikko's measurement on a real board (56 C before, 49 C after three changes, CHANGELOG v0.3.0) are thrown away. A result is given as the
// middle and the range of 90 % of the draws; a claim about an order ("A is cooler than B") must hold in EVERY draw.
// gcc -O2 -I../firmware/main/targets/esp32 heat_sim.c -lm && ./a.out
#include <math.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include "low_power.h"
#include "gen_rest.h"
enum { SAMPLES = 4000 };
static int failed;
static void check(bool ok, const char *what) { printf("%s  %s\n", ok ? "ok    " : "FAILED", what); failed += !ok; }
static uint64_t rs = 88172645463325252ull;
static double uni(void) { rs ^= rs << 13; rs ^= rs >> 7; rs ^= rs << 17; return (double)(rs * 2685821657736338717ull >> 11) / 9007199254740992.; }
static double uni2(void) { static unsigned long long r = 99; r ^= r << 13; r ^= r >> 7; r ^= r << 17; return (r >> 11) / 9007199254740992.; }      // apart, so that the other draws stay the same
static double in(double a, double b) { return a + (b - a) * uni(); }

// 1. Packets: how many are received, and how old the stick values are
typedef struct { double rec, reply, avg, max, gap[20]; } link_t;        // received and replies per second; age in ms; pauses per second, by length in slots
static link_t link_run(int every, int denom, int us, int loss) {
    lp_t s = {.fresh = true, .penalty = LP_MIN}; const lp_in_t p = {.every = every, .denom = denom, .reply = denom ? 1 : 0, .hop = 2, .hop0 = -7}; enum { N = 200000 };
    int32_t plan = -1, pend = -1, last = 0; bool good = false; long rec = 0, rep = 0, sum = 0, gap[20] = {0}; int max = 0, from = 0; srand(7);
    for (int32_t n = 0; n < N; n++) {
        if (pend >= 0) { if (good) last = pend; lp_result(&s, pend, denom, good, false); pend = -1; }
        if (plan < n) plan = lp_plan(&s, &p, n);
        const bool lost = rand() % 100 < loss;
        if (plan == n && !lp_listens(n, denom)) { s.sent = n; pend = n; good = !lost; if (n > 2000) { rec++; gap[n - from < 19 ? n - from : 19]++; } from = n; }
        if (n > 2000) { rep += lp_listens(n, denom); const int a = n - last; sum += a; if (a > max) max = a; }
    }
    const double sec = (N - 2000) * us * 1e-6; link_t l = {rec / sec, rep / sec, sum * us / 1000. / (N - 2000), max * us / 1000.}; for (int i = 0; i < 20; i++) l.gap[i] = gap[i] / sec; return l;
}

// 2. Current, mA. One draw of everything that is not known.
typedef struct { double clocks, volt, act, robot, stage1, decode, pll, board, txlow, room, more, duty, spin, wake; } draw_t;
static draw_t draw(void) {
    return (draw_t){.clocks = uni(),            // peripheral clocks: none (0) to all (1), the datasheet's two columns
        .volt = in(1, 1.1),                     // slow clock at the voltage of the fast one: up to 10 % more than the table
        .act = in(18.3, 39.5),                  // a busy core at 240 MHz: ordinary (51.2 - 32.9) to vector instructions (72.4 - 32.9)
        .robot = in(20, 80),                    // us per motor frame, 500 per second
        .stage1 = in(100, 700), .decode = in(300, 3000),        // us per packet: first filter; decoder (it keeps up with 500 Hz, so below 2 ms there and 4 here)
        .pll = in(0, 35),                       // of the receiver's 55 mA: what stays on between packets (the frequency generator)
        .board = in(0, 10), .txlow = in(116, 193),              // LED, regulator; sending at -15 to 9 dBm
        .room = in(18, 28), .more = in(0, 12), .duty = in(.6, .95), .spin = in(.5, 1.5),        // our board: how far from settled it was; search: receiver on, cores busy
        .wake = 200 * pow(40, uni2()) };        // us, 0.2 to 8 ms: the radio back from off
}
enum { RX = 55, TX = 340 };                     // 88 - 32.9: receiver on with idle cores; 802.11b at 21 dBm, the most it can draw
static double idle(const draw_t *d, int mhz) {
    const double lo = mhz == 240 ? 32.9 : mhz == 80 ? 22.0 : 13.2, hi = mhz == 240 ? 47.6 : mhz == 80 ? 36.1 : 18.8;
    return (lo + (hi - lo) * d->clocks) * (mhz == 240 ? 1 : d->volt);
}
typedef struct { const char *name; int every, denom, us, mhz, rec_us; bool txlow, pll_off; int gen; link_t l; } mode_t_;      // gen: 1, radio off between packets as gen_rest.h does it
static double part[5];                          // of the last call: waiting, frequency generator, cores, receiver, replies
static double current(const draw_t *d, const mode_t_ *m) {
    const double dec = m->us < 4000 ? .6 : 1, on = m->l.rec * (m->rec_us + 278) * 1e-6;        // awake 278 us before each recording
    const double awake = on + m->l.rec * (d->stage1 + d->decode) * dec * 1e-6 + m->l.reply * 5400e-6, slow = awake > 1 ? 0 : 1 - awake;      // a reply: 2.2 ms to prepare, 3.2 ms on the air
    const double busy = m->l.rec * (d->stage1 + d->decode + 60) * dec * 1e-6 + m->l.reply * 5400e-6;
    double off = 0, back = 0;                    // share of time off, and coming back: receiver on, one core busy, 240 MHz
    if (m->gen) { const gen_t g = {.wake = (int)d->wake, .uses = GEN_TRIAL};
        for (int k = 1; k < 20; k++) { const int t = gen_off_time(&g, true, (int64_t)(k * m->us - m->rec_us - 278 - d->stage1 - d->decode)); if (t) { off += m->l.gap[k] * t * 1e-6; back += m->l.gap[k] * d->wake * 1e-6; } } }
    part[0] = d->board + idle(d, 240) * (1 - slow) + idle(d, m->mhz) * slow; part[1] = (m->pll_off ? 0 : d->pll) * (1 - on); part[2] = d->act * (busy + 500 * d->robot * 1e-6);
    part[3] = RX * on; part[4] = m->l.reply * 3200e-6 * ((m->txlow ? d->txlow : TX) - 33);
    part[3] += back * (idle(d, 240) - idle(d, m->mhz) + d->act + RX); part[1] -= off * d->pll;
    return part[0] + part[1] + part[2] + part[3] + part[4];
}
static double search_current(const draw_t *d, double share) {           // share: how much of the time it searches; the rest it rests
    return d->board + idle(d, 240) + share * (RX * d->duty + d->pll * (1 - d->duty) + d->act * d->spin) + (1 - share) * d->pll;
}
// villimikko's board: before (receiver always on, whole packets, core 0 in a loop) and after (off between recordings, halves, core 0 asleep half of the time)
static bool plausible(const draw_t *d) {
    const double room = in(18, 28), k = d->act * 248e-6, before = d->board + idle(d, 240) + RX + 18.3 + k * (d->stage1 * 2 + d->decode * 1.3);
    const double after = d->board + idle(d, 240) + RX * .325 + d->pll * .675 + 18.3 * .5 + k * (d->stage1 + d->decode), t = room + (56 - room) * after / before;
    return fabs(t - 49) <= 1.5;
}
static int cmp(const void *a, const void *b) { const double x = *(const double *)a, y = *(const double *)b; return (x > y) - (x < y); }
static double q(double *v, double p) { qsort(v, SAMPLES, sizeof *v, cmp); return v[(int)(p * (SAMPLES - 1))]; }

// 3. Reaction: a driver keeps the robot pointed at a moving opponent. Driver: 0.2 s of delay, then corrects in proportion (the usual crossover model). Robot: turns
// at the commanded rate after 60 ms. The stick values are as old as the link makes them. Result: mean error, relative to receiving every packet.
static double steer(int every, int us) {
    lp_t s = {.fresh = true, .penalty = LP_MIN}; const lp_in_t p = {.every = every, .denom = 64, .reply = 1, .hop = 2, .hop0 = -7};
    static double err[400]; memset(err, 0, sizeof err); double yaw = 0, rate = 0, cmd = 0, e2 = 0; long c = 0; int32_t plan = -1, sent = -1;
    for (long k = 0; k < 2000000; k++) {        // steps of 1 ms
        const double t = k * 1e-3, target = 60 * sin(1.1 * t) + 35 * sin(2.3 * t + 1) + 20 * sin(3.7 * t + 2);        // degrees
        err[k % 400] = target - yaw; const double stick = 3.2 * err[(k + 200) % 400];
        if (k % (us / 1000) == 0) { const int32_t n = (int32_t)(k / (us / 1000)); if (sent >= 0) { lp_result(&s, sent, 64, true, false); sent = -1; } if (plan < n) plan = lp_plan(&s, &p, n); if (plan == n && !lp_listens(n, 64)) { sent = n; cmd = stick; } }
        rate += (cmd - rate) / 60; yaw += rate * 1e-3; if (k > 5000) { e2 += err[k % 400] * err[k % 400]; c++; }
    }
    return sqrt(e2 / c);
}

// 4. The board measures whether switching the radio off is cooler (met_step in gen_rest.h). Chip on a board: 10 to 40 % of the rise comes within seconds, the rest in
// minutes. The start is anything from cold to hot from searching, the room drifts by up to 3 degrees per hour, and the sensor is off by up to 5 degrees, noisy, and gives whole degrees.
static double uni3(void) { static unsigned long long r = 4242; r ^= r << 13; r ^= r >> 7; r ^= r << 17; return (r >> 11) / 9007199254740992.; }
static int measured(double on, double off) {             // degrees above the room with the radio left on, and switched off between packets
    const double part = .1 + .3 * uni3(), fast = 5 + 15 * uni3(), slow = 120 + 600 * uni3(), room = -3 + 6 * uni3(), sensor = -5 + 10 * uni3(), noise = .5 * uni3(), wave = 6.283 * uni3(), start = 74 * uni3();
    double a = part * start, b = (1 - part) * start; meter_t m = {0};
    for (int t = 0;; t += 2) {
        const double to = met_off(&m) ? off : on; a += (part * to - a) * (1 - exp(-2 / fast)); b += ((1 - part) * to - b) * (1 - exp(-2 / slow));
        const int r = met_step(&m, (int)lrint(24 + a + b + sensor + room * t / 3600. + .5 * sin(t * 6.283 / 1800 + wave) + noise * (uni3() + uni3() - 1)), 2); if (r) return r;
    }
}

// Everything the page web/research.html shows: ./a.out page > ../web/heat-data.js
static void page(void) {
    static const int every[] = {1, 2, 4, 8, 16, 0}, clock[] = {240, 80, 40, 3}; static double deg[24][SAMPLES]; double sum[24] = {0}, parts[24][5] = {{0}}; mode_t_ m[24];      // clock 3: 40 MHz and the radio off, where the board finds that cooler
    for (int i = 0; i < 24; i++) { m[i] = (mode_t_){"", every[i % 6], 128, 4000, i < 18 ? clock[i / 6] : 40, 1024, .gen = i >= 18}; if (every[i % 6]) m[i].l = link_run(every[i % 6], 128, 4000, 0); }
    for (int s = 0; s < SAMPLES; s++) {
        draw_t d; do d = draw(); while (!plausible(&d));
        const double k = (91 + d.more - d.room) / search_current(&d, 1);
        for (int i = 0; i < 24; i++) { const mode_t_ *x = &m[i]; if (i >= 18 && measured(k * current(&d, &m[i - 6]), k * current(&d, x)) < 0) x = &m[i - 6]; const double c = current(&d, x); sum[i] += c; for (int p = 0; p < 5; p++) parts[i][p] += part[p]; deg[i][s] = k * c; }
    }
    printf("// Made by tests/heat_sim.c. Simulated, not measured. parts, mA: waiting, frequency generator, cores, receiver, replies. lo, mid, hi: degrees above the room. clock 3: 40 MHz and the radio off between packets, where the board has measured that this is cooler.\nconst HEAT = {\n  modes: [\n"); double f[3] = {0};
    for (int i = 0; i < 24; i++) {
        const double lo = q(deg[i], .05), mid = q(deg[i], .5), hi = q(deg[i], .95); if (!every[i % 6]) { if (i < 18) { f[0] = lo; f[1] = mid; f[2] = hi; } continue; }
        printf("    { every: %d, clock: %d, rec: %.1f, avg: %.1f, max: %.0f, mA: %.1f, lo: %.1f, mid: %.1f, hi: %.1f, parts: [", every[i % 6], clock[i / 6], m[i].l.rec, m[i].l.avg, m[i].l.max, sum[i] / SAMPLES, lo, mid, hi);
        for (int p = 0; p < 5; p++) printf("%s%.2f", p ? ", " : "", parts[i][p] / SAMPLES); printf("] },\n");
    }
    printf("  ],\n  floor: { lo: %.1f, mid: %.1f, hi: %.1f },\n  strips: {      // one letter per packet: received, slept through, telemetry reply\n", f[0], f[1], f[2]);
    for (int e = 0; e < 5; e++) {
        lp_t s = {.fresh = true, .penalty = LP_MIN}; const lp_in_t p = {.every = every[e], .denom = 128, .reply = 1, .hop = 2, .hop0 = -7}; int32_t plan = -1, sent = -1, from = 0; printf("    %d: \"", every[e]);
        for (int32_t n = 0; n < 1100 && (!from || n < from + 64); n++) {         // from a received packet on
            if (sent >= 0) { lp_result(&s, sent, 128, true, false); sent = -1; }
            if (plan < n) plan = lp_plan(&s, &p, n);
            const bool reply = lp_listens(n, 128), got = plan == n && !reply; if (got) sent = n; if (got && n >= 1000 && !from) from = n; if (from) putchar(reply ? 'T' : got ? 'R' : '-');
        }
        printf("\",\n");
    }
    const double base = steer(1, 4000); printf("  },\n  steer: { "); for (int e = 0; e < 5; e++) printf("%d: %.1f%s", every[e], 100 * (steer(every[e], 4000) / base - 1), e < 4 ? ", " : " },      // more aiming error, %\n};\n");
}

int main(int argc, char **argv) {
    if (argc > 1 && !strcmp(argv[1], "page")) { page(); return 0; }
    static mode_t_ m[] = {
        {"every packet, 240 MHz", 1, 64, 4000, 240, 1024}, {"1 in 2", 2, 64, 4000, 240, 1024}, {"1 in 4", 4, 64, 4000, 240, 1024}, {"1 in 8", 8, 64, 4000, 240, 1024}, {"1 in 16", 16, 64, 4000, 240, 1024},
        {"1 in 8, whole packets", 8, 64, 4000, 240, 2048}, {"1 in 8, telemetry 1:128", 8, 128, 4000, 240, 1024}, {"the same at 80 MHz", 8, 128, 4000, 80, 1024}, {"the same at 40 MHz", 8, 128, 4000, 40, 1024},
        {"+ replies at low power", 8, 128, 4000, 40, 1024, true}, {"+ no replies at all", 8, 0, 4000, 40, 1024}, {"+ frequency gen. off", 8, 0, 4000, 40, 1024, false, true},
        {"500 Hz, 1 in 16, 40 MHz", 16, 128, 2000, 40, 900}, {"every packet, 40 MHz", 1, 128, 4000, 40, 1024}, {"1 in 4, 40 MHz", 4, 128, 4000, 40, 1024}, {"every packet, tlm 1:128", 1, 128, 4000, 240, 1024}, {"1 in 8, 40 MHz, radio off", 8, 128, 4000, 40, 1024, .gen = 1}, {"1 in 4, 40 MHz, radio off", 4, 128, 4000, 40, 1024, .gen = 1} };
    enum { M = sizeof m / sizeof *m, ALL = 0, IN2, IN4, IN8, IN16, WHOLE, T128, C80, C40, LOW, NOTX, NOPLL, F500, ALL40, IN4_40, ALL128, GEN8, GEN4 };
    static double cur[M + 6][SAMPLES], deg[M + 6][SAMPLES];
    for (int i = 0; i < M; i++) m[i].l = link_run(m[i].every, m[i].denom, m[i].us, 0);
    mode_t_ zero240 = {.us = 4000, .mhz = 240}, zero80 = {.us = 4000, .mhz = 80}, zero40 = {.us = 4000, .mhz = 40}; long tried = 0; bool order[16]; for (int i = 0; i < 16; i++) order[i] = true;
    double least = 1e9, dmax[5] = {0}, most5 = 1e9; int hotter = 0, better = 0, slowbad = 0, quick = 0; double gworst = -1e9, gbest = 1e9; static double gain[SAMPLES], safe[2][SAMPLES], degk[SAMPLES];
    int wrong[2] = {0}, kept[2] = {0}, helped = 0, hotcase = 0; double top = 0, missed[2] = {0}, harm = 0;
    for (int s = 0; s < SAMPLES; s++) {
        draw_t d; do { d = draw(); tried++; } while (!plausible(&d));
        for (int i = 0; i < M; i++) cur[i][s] = current(&d, &m[i]);
        cur[M][s] = current(&d, &zero240); cur[M + 1][s] = current(&d, &zero80); cur[M + 2][s] = current(&d, &zero40); cur[M + 3][s] = search_current(&d, 1); cur[M + 4][s] = search_current(&d, 1 / 3.); cur[M + 5][s] = .24 + d.board;
        const double k = (91 + d.more - d.room) / cur[M + 3][s];                                 // degrees per mA, from our own board: 91 C while searching, still rising
        for (int i = 0; i < M + 6; i++) deg[i][s] = k * cur[i][s];
        #define C(i) cur[i][s]
        order[0] &= C(IN2) < C(ALL) && C(IN4) < C(IN2) && C(IN8) < C(IN4) && C(IN16) < C(IN8);
        hotter += C(M + 3) > C(ALL); const double gen = C(NOTX) - C(NOPLL); if (gen > dmax[4]) dmax[4] = gen; if (C(F500) - C(C40) < most5) most5 = C(F500) - C(C40);
        order[1] &= C(M) < C(IN16); order[2] &= C(IN8) - C(IN16) < 5; order[3] &= C(C80) < C(T128) && C(C40) < C(C80); order[4] &= C(M) > C(C40);
        order[5] &= C(T128) < C(IN8) && C(NOTX) < C(LOW) && C(LOW) < C(C40); order[6] &= C(WHOLE) > C(IN8); order[7] &= C(F500) > C(C40); order[8] &= C(M + 2) < C(NOTX); order[9] &= C(M + 5) < C(M + 2);
        order[10] &= C(M + 3) > C(IN8); order[11] &= C(M + 4) < C(M + 3); order[12] &= C(ALL40) > C(C40);
        { const double g = gain[s] = C(C40) - C(GEN8); better += g > 0; if (g < gbest) gbest = g; if (g > gworst) gworst = g; if (d.wake < 2000 && d.pll > 5) { quick++; slowbad += g <= 0; } }
        for (int i = 0; i < 2; i++) {           // 1 in 8, 1 in 4
            const mode_t_ *x = &m[i ? IN4_40 : C40]; const double k = degk[s] = (91 + d.more - d.room) / search_current(&d, 1), g = current(&d, x) - current(&d, &m[i ? GEN4 : GEN8]); int yes = 0;
            for (int j = 0; j < 5; j++) if (measured(k * current(&d, x), k * (current(&d, x) - g)) > 0) { yes++; if (g <= 0) { wrong[i]++; if (-g * k > harm) harm = -g * k; } } else if (g * k > missed[i]) missed[i] = g * k;
            kept[i] += yes; safe[i][s] = g * k * yes / 5;
            if (!i && g <= 0) {                  // could a better choice of pauses help here?
                const double E = idle(&d, 240) - idle(&d, 40) + d.act + RX; double best = 0; const gen_t w = {.wake = (int)d.wake, .uses = GEN_TRIAL};
                for (int n = 1; n < 20; n++) { const int t = gen_off_time(&w, true, (int64_t)(n * 4000 - 1024 - 278 - d.stage1 - d.decode)); const double p = x->l.gap[n] * (d.pll * t - d.wake * E) * 1e-6; if (t && p > 0) best += p; }
                hotcase++; helped += best > 0; if (best > top) top = best;
            }
        }
        if (C(M + 2) < least) least = C(M + 2);
        if (C(C40) - C(NOTX) > dmax[0]) dmax[0] = C(C40) - C(NOTX); if (C(C40) - C(M + 2) > dmax[1]) dmax[1] = C(C40) - C(M + 2); if (C(IN8) - C(IN16) > dmax[2]) dmax[2] = C(IN8) - C(IN16);
    }
    printf("%d of %ld draws agree with the measurement on villimikko's board.\n\n%-27s %8s %6s %6s %16s %22s\n", SAMPLES, tried, "250 Hz, connected", "packets", "age", "oldest", "current, mA", "degrees above room, C");
    static const char *extra[] = {"receives nothing, 240 MHz", "receives nothing, 80 MHz", "receives nothing, 40 MHz", "searching, no pauses", "searching a third of the time", "whole chip in light sleep"};
    for (int i = 0; i < M + 6; i++) {
        if (i == M) printf("\nFor comparison: limits, and searching\n");
        if (i < M) printf("%-27s %5.0f /s %4.0f ms %3.0f ms", m[i].name, m[i].l.rec, m[i].l.avg, m[i].l.max); else printf("%-27s %8s %7s %6s", extra[i - M], "", "", "");
        const double a = q(cur[i], .05), b = q(cur[i], .5), c = q(cur[i], .95), e = q(deg[i], .05), f = q(deg[i], .5), g = q(deg[i], .95); printf("  %4.0f (%3.0f to %3.0f)  %6.0f (%2.0f to %2.0f)\n", b, a, c, f, e, g);
    }
    printf("\nIn every draw:\n");
    check(order[0], "fewer packets are always cooler: all > 1 in 2 > 1 in 4 > 1 in 8 > 1 in 16");
    check(order[1], "FLOOR of skipping packets: receiving nothing at all at 240 MHz"); check(order[4], "1 in 8 at 40 MHz is cooler than that floor: the clock beats any skipping");
    printf("        1 in 16 instead of 1 in 8 saves %.1f mA at most\n", dmax[2]); check(order[2], "so skipping more than 1 in 8 saves less than 5 mA, and doubles the delay");
    check(order[3], "the slower the clock while waiting, the cooler: 240 > 80 > 40 MHz"); check(order[12], "both together are cooler than either alone");
    check(order[6], "half recordings are cooler than whole ones"); check(order[5], "fewer, weaker or no replies are cooler"); printf("        no replies at all would save %.1f mA at most\n", dmax[0]);
    printf("        500 Hz at 1 in 16 costs at least %.1f mA more\n", most5); check(order[7], "500 Hz with the same delay is never cooler");
    check(order[8], "FLOOR of everything the receiver does: a waiting processor at 40 MHz"); printf("        at most %.0f mA above it; that floor is never below %.0f mA\n", dmax[1], least);
    check(order[9], "only sleeping the whole chip goes lower; then motor signals, radio timing and the frequency generator stop"); check(order[10], "searching without pauses is hotter than driving at 1 in 8"); printf("        and hotter than receiving every packet in %.0f %% of the draws\n", 100. * hotter / SAMPLES);
    printf("        switching off the frequency generator could save up to %.0f mA, or nothing: the measurement on villimikko's board does not settle it (RBRF does)\n", dmax[4]); check(order[11], "pauses while searching always help");

    printf("\nThe whole radio off between packets (1 in 8, 40 MHz), if it needs 0.2 to 8 ms to come back:\n");
    printf("        saves %.0f mA (%.0f to %.0f); cooler in %.0f %% of the draws; at worst %.1f mA more, at best %.0f mA less\n", q(gain, .5), q(gain, .05), q(gain, .95), 100. * better / SAMPLES, -gbest, gworst);
    check(!slowbad && quick > 100, "always cooler if it comes back within 2 ms and the frequency generator draws more than 5 mA");

    printf("        why: in the %d hotter draws coming back costs more than the pause saves. Even a perfect choice of pauses helps in %d of them only, by %.1f mA at most\n", hotcase, helped, top);
    check(top < 2, "so choosing pauses cannot solve it: on such a board the best is not to use the mode");
    printf("\nThe board measures first and keeps the mode only if it is cooler. 5 measurements per draw, each with another board, room and sensor:\n");
    for (int i = 0; i < 2; i++) printf("        1 in %d: kept in %.0f %%, hotter in %d of %d; saves %.0f degrees (%.0f to %.0f); a saving it missed was %.1f degrees at most\n", i ? 4 : 8, kept[i] / (SAMPLES * .05), wrong[i], 5 * SAMPLES, q(safe[i], .5), q(safe[i], .05), q(safe[i], .95), missed[i]);
    { int no = 0; for (int i = 0; i < 20000; i++) { const double t = 20 + 60 * uni3(); no += measured(t, t + 5 * uni3()) > 0; } printf("        20000 more boards on which it is 0 to 5 degrees hotter: kept on %d\n", no); check(!wrong[0] && !wrong[1] && !no, "never kept where it is hotter"); }

    printf("\nKeeping the robot pointed at a moving opponent, mean error\n"); const double base = steer(1, 4000); double e8 = 0, e16 = 0;
    for (int e = 1; e <= 16; e *= 2) { const double r = steer(e, 4000); printf("        1 in %-2d  %5.2f degrees  %+5.1f %%\n", e, r, 100 * (r / base - 1)); if (e == 8) e8 = r / base - 1; if (e == 16) e16 = r / base - 1; }
    check(e8 < .05, "1 in 8: less than 5 % worse than every packet"); check(e16 > e8 * 1.7, "1 in 16: about twice that");
    printf(failed ? "%d FAILED\n" : "all passed\n", failed); return failed != 0;
}
