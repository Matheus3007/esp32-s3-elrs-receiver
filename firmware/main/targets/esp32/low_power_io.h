// SPDX-License-Identifier: GPL-3.0-or-later
// Low power on the board (the rules are in low_power.h). All of it runs on core 0, in the receiver's loop.
#pragma once
#include "esp_system.h"
static lp_in_t lp_input(int32_t n_ref, int idx_ref) {
    const bool armed = chan_armed || robot.armed, late = reply_late && tx_quick && rp->code == 27 && !tune.dual;
    return (lp_in_t){.every = armed ? lp_cfg.armed : lp_cfg.idle, .denom = combo.rx.denom, .reply = !tune.on ? 0 : late ? 1 : 2,
                     .confirm = combo.data_wait && ota_seven && combo.rx.ack_time <= combo.data_time, .hop = rp->hop, .hop0 = (n_ref >> rp->hop) - idx_ref};
}
// Rest instead of searching? Called on every turn. Hearing any packet of ours starts the time again.
static bool lp_searching(int64_t now, bool found, bool allowed) {
    static int64_t begun; static unsigned seen; static bool resting;
    cpu_slow_on = lp_cfg.clock;
    if (!begun || found || seen != dual.acq_pkts || hold.on) { begun = now; seen = dual.acq_pkts; }
    const bool rest = allowed && begun != now && lp_search_rest(&lp_cfg, (uint32_t)((now - begun) / 1000), robot.armed || robot.resume, robot_chip >= LP_HOT);
    if (rest && !resting) rx_rest();
    if (!rest && resting) rx_wake();
    return resting = rest;
}
// One line per second for tools/heat_log.py. rx: percent of the time the receiver was on. dec: how busy the decoder was. slow: percent of the time at 80 MHz. missed: wanted but not received.
static void lp_log(int64_t now) {
    static int64_t next, last, rest0, slow0; static uint64_t busy0; static unsigned good0, missed0, saved0, boosts0; static bool was;
    if (!lp_logging) { was = false; return; }
    if (was && now < next) return;
    const int64_t rest = rx_rest_us + (rx_resting ? now - rx_rest_at : 0), slow = cpu_slow_total();
    if (was) {
        const int64_t span = now - last; const bool link = dual.locked && !probe;
        ELRS_REPLY("RBL ms=%lld chip=%d state=%s link=%d hz=%d every=%d rx=%d dec=%d good=%u missed=%u slept=%u boosts=%u full=%d link_ms=%d tx=%u gap_us=%d frames=%u slow=%d reset=%d\n",
            (long long)(now / 1000), robot_chip, robot_text[robot.state], (int)link, rp->hz, chan_armed || robot.armed ? lp_cfg.armed : lp_cfg.idle,
            (int)(100 - (rest - rest0) * 100 / span), (int)((int64_t)(dual.busy_us - busy0) * 100 / span), lp.good - good0, lp.missed - missed0, lp.saved - saved0, lp.boosts - boosts0,
            (int)(link && lp_full(&lp, lp.last)), out_seen ? (int)(out_clock() - out_ms) : -1, combo.attempts, robot_late_max, robot_frames, (int)((slow - slow0) * 100 / span), (int)esp_reset_reason());
        robot_late_max = 0;
    }
    was = true; last = now; next = now + 1000000; rest0 = rest; slow0 = slow; busy0 = dual.busy_us; good0 = lp.good; missed0 = lp.missed; saved0 = lp.saved; boosts0 = lp.boosts;
}
