// SPDX-License-Identifier: GPL-3.0-or-later
// The radio off between packets (gen_rest.h), with the real planner and a made-up radio: slow, uneven, broken, with packets lost for other reasons.
// 250 Hz, 1 in 8, telemetry 1:128. gcc -O2 -I../firmware/main/targets/esp32 gen_test.c && ./a.out
#include <stdio.h>
#include <stdlib.h>
#include "low_power.h"
#include "gen_rest.h"
static int failed;
static void check(bool ok, const char *what) { printf("%s  %s\n", ok ? "ok    " : "FAILED", what); failed += !ok; }
typedef struct { int wake, jitter, loss, dies, hurt; } radio_t;              // us; chance of a lost packet in 1000, always (loss) and only after a pause (hurt); dies: hears nothing after a pause, for this many slots
typedef struct { double off, late, lost, before; bool ended, early; int ended_after, pauses; } out_t;    // off: share of time; late, lost: share of pauses
static out_t run(radio_t r, int seconds, int arm_at) {
    gen_t g = GEN_START; lp_t s = {.fresh = true, .penalty = LP_MIN}; const lp_in_t p = {.every = 8, .denom = 128, .reply = 1, .hop = 2, .hop0 = -7}; out_t o = {0};
    int64_t off = 0; long late = 0, lost = 0; int32_t deaf = -1; const int32_t N = seconds * 250;
    for (int32_t n = 0; n < N;) {
        const bool armed = n >= arm_at * 250; const int32_t m = lp_plan(&s, &p, n); if (lp_listens(m, 128)) { n = m + 1; continue; }
        const int64_t left = (int64_t)(m - n) * 4000 + 1200;                  // decoding is done: until the next recording
        const int t = gen_off_time(&g, armed, left); bool tardy = false;
        if (t) {
            if (armed && gen_trial(&g)) o.early = true;
            const int took = r.wake + (r.jitter ? rand() % r.jitter : 0); tardy = t + took > left; gen_woke(&g, took); off += t; o.pauses++; if (r.dies) deaf = m + r.dies;
        }
        const bool good = !tardy && m >= deaf && rand() % 1000 >= r.loss && !(t && rand() % 1000 < r.hurt); late += tardy;
        if (t) { lost += !good; if (gen_result(&g, good)) { o.ended = true; o.ended_after = o.pauses; } }
        s.sent = m; lp_result(&s, m, 128, good, armed); n = m + 1;
    }
    o.off = off / (N * 4000.); o.late = o.pauses ? (double)late / o.pauses : 0; o.lost = o.pauses ? (double)lost / o.pauses : 0; return o;
}
int main(void) {
    printf("Wake-up time against what is left of the pause (1 in 8, 36 packets per second):\n"); double last = 1; bool falls = true, late = true;
    for (int w = 250; w <= 16000; w *= 2) { const out_t o = run((radio_t){.wake = w, .jitter = w / 10}, 600, 10); printf("        %5d us: radio off %4.1f %% of the time, late %.2f %%\n", w, 100 * o.off, 100 * o.late); falls &= o.off <= last; last = o.off; late &= o.late < .01 && !o.ended; }
    check(falls, "the longer it takes to come back, the less it is off"); check(late, "up to 16 ms with 10 % jitter: late in less than 1 % of the pauses, never ended");
    { const out_t o = run((radio_t){.wake = 1000, .jitter = 4000}, 600, 10); printf("        very uneven, 1 to 5 ms: late %.2f %%\n", 100 * o.late); check(o.late < .05 && !o.ended, "a very uneven radio: late in less than 5 %"); }
    check(!run((radio_t){.wake = 30000}, 600, 10).off || run((radio_t){.wake = 30000}, 600, 10).pauses < 100, "too slow to be worth it: hardly ever tried");
    check(!run((radio_t){.wake = 1000}, 600, 0).pauses, "armed from the start: never used, it has not proven itself");
    { const out_t o = run((radio_t){.wake = 1000}, 600, 1); check(!o.early, "armed during the trial: not used until it has passed"); }
    printf("Packets lost for other reasons, 10 hours. The planner then receives more of them, so there are fewer pauses:\n"); bool kept = true;
    for (int l = 10; l <= 50; l += 20) { const out_t o = run((radio_t){.wake = 1000, .loss = l}, 36000, 10); printf("        %d %% lost: %d pauses, off %.1f %% of the time%s\n", l / 10, o.pauses, 100 * o.off, o.ended ? ", ENDED" : ""); kept &= !o.ended; }
    check(kept, "up to 5 % lost for other reasons: never ended in 10 hours");
    printf("Packets lost because of the pause, not armed (armed, it is not even used before 64 good ones):\n"); bool stops = true;
    for (int h = 150; h <= 600; h *= 2) { const out_t o = run((radio_t){.wake = 1000, .hurt = h}, 3600, 3600); printf("        %d %% of them: ended after %d pauses\n", h / 10, o.ended_after); stops &= o.ended && o.ended_after < 2000; }
    check(stops, "15 % or more lost because of it: ended within 2000 pauses");
    { const out_t o = run((radio_t){.wake = 1000, .dies = 2}, 600, 10); printf("        ended after %d pauses\n", o.ended_after); check(o.ended && o.ended_after <= 8, "every first packet lost: ended after 8 pauses, while not armed"); }
    { const out_t o = run((radio_t){.wake = 1000, .loss = 0, .dies = 0}, 600, 10); check(o.off > .7 && !o.lost, "a good radio that needs 1 ms: off for over 70 % of the time, nothing lost"); }
    { met_result_t r = {1, 4, 64, 0, 250, 1000}; gen_t g = {.mean = 1200, .uses = GEN_TRIAL}; bool ok = met_holds(&r, 4, 64, 250, &g) && met_holds(&r, 8, 128, 250, &g) && met_holds(&r, 8, 0, 250, &g);
      ok &= !met_holds(&r, 2, 64, 250, &g) && !met_holds(&r, 8, 32, 250, &g) && !met_holds(&r, 8, 128, 500, &g); g.mean = 1300; ok &= !met_holds(&r, 8, 128, 250, &g); g.mean = 1000; g.known = true; g.wake = 1000; gen_woke(&g, 8000); ok &= met_holds(&r, 8, 128, 250, &g); r.result = 2; ok &= !met_holds(&r, 8, 128, 250, &g); r.result = 0; ok &= !met_holds(&r, 8, 128, 250, &g);
      check(ok, "a measurement holds for longer pauses only, at the same rate, with a radio that is not slower"); }
    { meter_t m = {0}; int s = 0, r; while (!(r = met_step(&m, met_off(&m) ? 50 : 52, 2))) s += 2; check(r == 1 && s < 6 * MET_S && s > 5 * MET_S, "two degrees cooler: found after 48 minutes"); m = (meter_t){0}; while (!(r = met_step(&m, met_off(&m) ? 51 : 52, 2))); check(r == -1, "one degree is not enough: the sensor gives whole degrees"); }
    printf(failed ? "%d FAILED\n" : "all passed\n", failed); return failed != 0;
}
