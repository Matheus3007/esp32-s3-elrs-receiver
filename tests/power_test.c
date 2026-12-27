// SPDX-License-Identifier: GPL-3.0-or-later
// Low power: which packets are received, and what that does to switches, arming, failsafe, telemetry and the search.
// gcc -I../firmware/main/targets/esp32 -I../firmware/main/elrs power_test.c && ./a.out
#include <stdio.h>
#include <stdlib.h>
#include "low_power.h"
#include "robot.h"
static int failed;
enum { A = 8, I = 8 };        // the default setting
static void check(bool ok, const char *what) { printf("%s  %s\n", ok ? "ok    " : "FAILED", what); failed += !ok; }
static lp_in_t in(int every, int denom, int reply) { return (lp_in_t){.every = every, .denom = denom, .reply = reply, .hop = 2, .hop0 = -7}; }
static const int ratios[] = {0, 2, 4, 8, 16, 32, 64, 128};
#define EACH_RATIO(d) for (unsigned d##_ = 0, d; d##_ < 8 && (d = (unsigned)ratios[d##_], 1); d##_++)

// The receiver, the decoder and the robot, slot by slot. The result of a packet is known one slot later, as on the board.
typedef struct { lp_t lp; robot_t r; robot_cfg_t cfg; int32_t plan, pend; bool pend_good, pend_arm, arm; uint16_t us[16]; uint32_t pkt; int32_t last_good; int recorded; } sim_t;
static void sim_init(sim_t *s) { memset(s, 0, sizeof *s); s->lp = (lp_t){.fresh = true, .penalty = LP_MIN}; s->cfg = (robot_cfg_t)ROBOT_DEFAULTS; for (int i = 0; i < 16; i++) s->us[i] = 1500; s->us[2] = 1000; s->plan = -1; s->pend = -1; s->last_good = -1000; }
static void sim_slot(sim_t *s, int32_t n, int armed, int idle, int denom, bool sw, bool lost) {
    if (s->pend >= 0) { if (s->pend_good) { s->arm = s->pend_arm; s->pkt++; s->last_good = n; } lp_result(&s->lp, s->pend, denom, s->pend_good, s->arm); s->pend = -1; }
    const lp_in_t i = in(s->arm || s->r.armed ? armed : idle, denom, denom ? 1 : 0);
    if (s->plan < n) s->plan = lp_plan(&s->lp, &i, n);
    if (s->plan == n && !lp_listens(n, denom)) { s->recorded++; s->lp.sent = n; s->pend = n; s->pend_good = !lost; s->pend_arm = sw; }
    for (int k = 0; k < 2; k++) { const robot_in_t ri = {(n - s->last_good) * 4 <= 250, s->arm, s->pkt, s->us}; robot_step(&s->cfg, &s->r, &ri); }        // 500 times per second
}
int main(void) {
    static lp_t s;
    // the plan alone, after the first 64 slots
    int worst = 0, share4 = 0, share8 = 0; bool sync = true, reply = true, fresh = true, seven = true, small = true; int sw_gap[9] = {0};
    for (int e = 2; e <= 8; e *= 2) EACH_RATIO(d) for (int late = 0; late < 3; late++) {
        lp_in_t p = in(e, (int)d, d ? late : 0); s = (lp_t){.fresh = true, .penalty = LP_MIN}; int32_t last = 63; int last_sw[8]; for (int k = 0; k < 8; k++) last_sw[k] = 63; int count = 0; static bool rec[40000]; memset(rec, 0, sizeof rec);
        for (int32_t n = 0; n < 40000 - 32; n++) { n = lp_plan(&s, &p, n); rec[n] = true; }
        for (int32_t n = 64; n < 39000; n++) {
            if (p.reply && d && d < 8) { small &= rec[n]; continue; }
            if (d && !(n & (int)(d - 1))) { if (rec[n]) sync = false; if (p.reply) { reply &= rec[n - p.reply]; int k = n - p.reply - 1; while (!rec[k] || lp_listens(k, (int)d)) k--; fresh &= n - k <= 8; } continue; }
            if (((n >> 2) + 7) % 80 == 0) sync &= rec[n];
            if (!rec[n]) continue;
            count++; if (n - last > worst) worst = n - last; last = n;
            const int w = ota_wide_switch((unsigned)n); if (n - last_sw[w] > sw_gap[e]) sw_gap[e] = n - last_sw[w]; last_sw[w] = n;
        }
        if (e == 4 && d == 64 && late == 1) share4 = count * 1000 / (39000 - 64);
        if (e == 8 && d == 64 && late == 1) share8 = count * 1000 / (39000 - 64);
        p.confirm = true; for (int32_t n = 64; n < 5000; n++) if (ota_wide_switch((unsigned)n) == 7 && !lp_listens(n, (int)d)) { s.full_until = 0; seven &= lp_want(&s, &p, n); }
    }
    printf("        received: %d.%d %% at 1 in 4, %d.%d %% at 1 in 8. Longest pause %d slots. Each Wide switch at least every %d / %d slots\n", share4 / 10, share4 % 10, share8 / 10, share8 % 10, worst, sw_gap[4], sw_gap[8]);
    check(worst <= 11, "pauses stay below the 50 ms after which the receiver plans again, at every telemetry ratio");
    check(share4 < 300 && share8 < 190, "share of packets as intended");
    check(sw_gap[4] <= 130 && sw_gap[8] <= 260, "every switch comes by: within 0.52 s at 1 in 4, 1.04 s at 1 in 8 (250 Hz)");
    check(sync, "the whole hop on the SYNC channel is received; slots in which the transmitter listens are not"); check(reply, "always awake just before a reply"); check(fresh, "and with a packet at most 8 slots old"); check(small, "replies at 1:2 and 1:4: everything is received"); check(seven, "waiting for a confirmation: every packet that can carry it");
    { lp_in_t p = in(1, 64, 1); s = (lp_t){.fresh = true, .penalty = LP_MIN}; bool ok = true; for (int32_t n = 0; n < 5000; n++) ok &= lp_plan(&s, &p, n) == n; check(ok && !s.saved, "switched off (1): every slot, as before"); }
    // no loss: hardly ever more than planned
    { sim_t m; sim_init(&m); for (int32_t n = 0; n < 20000; n++) sim_slot(&m, n, A, I, 64, false, false); const int all = m.recorded; check(all < 20000 * 20 / 100 && !m.lp.missed, "good signal, not armed: less than 20 % of the packets");
      for (int32_t n = 20000; n < 40000; n++) sim_slot(&m, n, A, I, 64, true, false); check(m.r.armed && m.recorded - all < 20000 * 20 / 100, "good signal, armed: less than 20 %"); }
    // arming and disarming at every moment, against receiving everything
    { int off[2] = {0}, on[2] = {0}; for (int full = 0; full < 2; full++) for (int start = 3000; start < 3000 + 512; start++) {
          sim_t m; sim_init(&m); int32_t n = 0; const int a = full ? 1 : A, i = full ? 1 : I;
          for (; n < start; n++) sim_slot(&m, n, a, i, 64, false, false);
          int t = 0; for (; !m.r.armed && t < 1000; t++) sim_slot(&m, n++, a, i, 64, true, false); if (t > on[full]) on[full] = t;
          for (int k = 0; k < 2000 + start % 64; k++) sim_slot(&m, n++, a, i, 64, true, false);
          for (t = 0; m.r.armed && t < 1000; t++) sim_slot(&m, n++, a, i, 64, false, false); if (t > off[full]) off[full] = t; }
      printf("        longest wait: arming %d ms (receiving everything: %d), disarming %d ms (%d)\n", on[0] * 4, on[1] * 4, off[0] * 4, off[1] * 4);
      check(off[0] * 4 <= 44, "disarming within 44 ms"); check(on[0] * 4 <= 60, "arming within 60 ms"); }
    // link lost while armed: motors stop in time, and everything is listened to until it is back
    { int longest = 0, shortest = 1000, back = 0; bool all = true; for (int start = 5000; start < 5000 + 512; start++) {
          sim_t m; sim_init(&m); int32_t n = 0; for (; n < 2000; n++) sim_slot(&m, n, A, I, 64, false, false); for (; n < start; n++) sim_slot(&m, n, A, I, 64, true, false);
          int t = 0; for (; m.r.armed && t < 1000; t++) sim_slot(&m, n++, A, I, 64, true, true); if (t > longest) longest = t; if (t < shortest) shortest = t;
          int rec = m.recorded; for (int k = 0; k < 64; k++) sim_slot(&m, n++, A, I, 64, true, true); all &= m.recorded - rec >= 62;
          for (t = 0; !m.r.armed && t < 1000; t++) sim_slot(&m, n++, A, I, 64, true, false); if (t > back) back = t; }
      printf("        link lost: stopped after %d to %d ms; link back: drives after %d ms at most\n", shortest * 4, longest * 4, back * 4);
      check(longest * 4 <= 262 && shortest * 4 >= 200, "failsafe time as without low power, never early by more than one pause"); check(all, "lost: every packet is wanted"); check(back * 4 <= 24, "back at once"); }
    // weak signal: random and in bursts. Longest time without a packet, against receiving everything
    { bool ok = true; for (int kind = 0; kind < 2; kind++) for (int pct = 1; pct <= 50; pct = pct < 5 ? pct + 2 : pct * 2) { int gap[2] = {0}, stops[2] = {0}, rec = 0; long sum[2] = {0};
          for (int full = 0; full < 2; full++) { sim_t m; sim_init(&m); srand(5); bool bad = false; bool was = false;
              for (int32_t n = 0; n < 300000; n++) { bool lost = rand() % 100 < pct; if (kind) { if (bad ? rand() % 8 == 0 : rand() % 800 < pct) bad = !bad; lost = bad; }
                  sim_slot(&m, n, full ? 1 : A, full ? 1 : I, 64, n > 500, lost); if (n < 2000) { gap[full] = 0; continue; }
                  const int g = n - m.last_good; sum[full] += g; if (g > gap[full]) gap[full] = g; stops[full] += was && !m.r.armed; was = m.r.armed; }
              if (!full) rec = (int)(m.recorded / 3000); }
          printf("        %2d %% lost %-9s received %3d %% of the time slots; oldest stick values %3d ms (all: %3d), on average %2ld ms (%2ld); stops %d (%d)\n", pct, kind ? "in bursts" : "at random", rec, gap[0] * 4, gap[1] * 4, sum[0] * 4 / 298000, sum[1] * 4 / 298000, stops[0], stops[1]);
          ok &= gap[0] <= gap[1] + 6 && stops[0] <= stops[1] + 1; if (pct >= 10 && !kind) ok &= rec > 85; }
      check(ok, "weak signal: with random losses nearly everything is received again; gaps grow by 24 ms at most"); }
    // link quality: what was slept through does not count
    { bool ok = true; for (int e = 4; e <= 8; e *= 2) for (int pct = 0; pct <= 30; pct += 30) { sim_t m; sim_init(&m); srand(3); long lq = 0; int c = 0; uint64_t valid = 0;
          for (int32_t n = 0; n < 60000; n++) { if (lp_listens(n, 64) && n > 1000) { const int tried = lp_tried(&m.lp, n, 64); int good = 0; for (int k = m.lp.sent == n - 1 && m.lp.done != n - 1 ? 2 : 1; k < 64; k++) good += valid >> (k - 1) & 1; if (tried) { lq += 100 * good / tried; c++; } if (!pct) ok &= good == tried; }
              const int before = m.recorded; const bool lost = rand() % 100 < pct; sim_slot(&m, n, e, e, 64, true, lost); valid = valid << 1 | (m.recorded > before && !lost); }
          const int mean = (int)(lq / (c ? c : 1)); if (abs(mean - (100 - pct)) > 6) { printf("        1 in %d, %d %% lost: %d\n", e, pct, mean); ok = false; } }
      check(ok, "link quality 100 % without losses and about 70 % with 30 % lost, at 1 in 4 and 1 in 8"); }
    // a new lock counts slots from somewhere else
    { sim_t m; sim_init(&m); for (int32_t n = 800000; n < 802000; n++) sim_slot(&m, n, A, I, 64, false, true); m.lp.fresh = true; m.plan = -1; m.pend = -1; const int32_t late = m.lp.full_until; lp_in_t p = in(8, 64, 1);
      (void)lp_plan(&m.lp, &p, 5); m.lp.full_until = late; int c = 0; for (int32_t n = 100; n < 1100; n++) c += lp_want(&m.lp, &p, n); check(c < 250, "a late result of the old lock does not keep the receiver on"); }
    // random use
    { bool ok = true; s = (lp_t){.fresh = true, .penalty = LP_MIN}; srand(9); int32_t n = 0; for (long i = 0; i < 3000000; i++) { lp_in_t p = in(1 << rand() % 4, ratios[rand() % 8], rand() % 3); p.confirm = rand() & 1; const int32_t m = lp_plan(&s, &p, n); ok &= m >= n && m - n <= 16; if (rand() % 9) lp_result(&s, m, p.denom, rand() % 3, rand() % 40 == 0); ok &= s.penalty >= LP_MIN && s.penalty <= LP_MAX; n = m + 1 + (rand() % 50 ? 0 : rand() % 200); if (rand() % 5000 == 0) { s.fresh = true; n = rand() % 1000; } } check(ok, "3 million random steps: never back, never more than 16 slots ahead"); }
    // the search
    { lp_cfg_t c = LP_DEFAULTS, none = {1, 1, 0}; long on = 0, on_hot = 0; bool fight = true, first = true, off = true; int longest = 0, run = 0, shortest = 1 << 30, awake = 0;
      for (uint32_t t = 0; t < 1200000; t += 5) { const bool r = lp_search_rest(&c, t, false, false); if (t < 30000) first &= !r; if (t >= 300000) { on += !r; on_hot += !lp_search_rest(&c, t, false, true); }
          if (t < 300000) fight &= !lp_search_rest(&c, t, true, true); off &= !lp_search_rest(&none, t, false, true); if (r) { run += 5; if (awake && awake < shortest) shortest = awake; awake = 0; if (run > longest) longest = run; } else { run = 0; awake += 5; } }
      check(first, "searching: no rest in the first 30 s"); check(fight, "lost while armed: no rest for 5 minutes, however hot"); check(off, "switched off: never"); check(on * 100 / 180000 == 33 && on_hot == on, "later it searches a third of the time"); check(longest <= 45000 && shortest >= 15000, "for at least 15 s at a time, with pauses of 45 s at most"); }
    { lp_cfg_t c = LP_DEFAULTS; bool ok = lp_cfg_ok(&c); ok &= c.armed == A && c.idle == I && !c.clock; c.armed = 16; ok &= !lp_cfg_ok(&c); c = (lp_cfg_t){4, 3, 1}; ok &= !lp_cfg_ok(&c); c = (lp_cfg_t){0, 8, 1}; ok &= !lp_cfg_ok(&c); c = (lp_cfg_t){8, 8, 1, 2}; ok &= lp_cfg_ok(&c); c.clock = 3; ok &= lp_cfg_ok(&c); c.clock = 4; ok &= !lp_cfg_ok(&c); check(ok, "settings: never below 1 in 8; the slower clock is off unless chosen"); }
    printf(failed ? "%d FAILED\n" : "all passed\n", failed); return failed != 0;
}
