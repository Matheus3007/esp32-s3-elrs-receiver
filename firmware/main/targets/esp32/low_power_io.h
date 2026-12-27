// SPDX-License-Identifier: GPL-3.0-or-later
// Low power on the board (the rules are in low_power.h). All of it runs on core 0, in the receiver's loop.
#pragma once
#include "esp_system.h"
static bool gen_measuring;                // is switching the radio off cooler on this board? (gen_rest.h) With the shorter pauses of the two settings: then it holds for both
static int lp_every(bool armed) {
    const int a = lp_cfg.armed, i = lp_cfg.idle; return armed ? a : gen_measuring && a > 1 && a < i ? a : i;
}
static lp_in_t lp_input(int32_t n_ref, int idx_ref) {
    const bool armed = chan_armed || robot.armed, late = reply_late && tx_quick && rp->code == 27 && !tune.dual;
    return (lp_in_t){.every = lp_every(armed), .denom = combo.rx.denom, .reply = !tune.on ? 0 : late ? 1 : 2,
                     .confirm = combo.data_wait && ota_seven && combo.rx.ack_time <= combo.data_time, .hop = rp->hop, .hop0 = (n_ref >> rp->hop) - idx_ref};
}
// Rest instead of searching? Called on every turn. Hearing any packet of ours starts the time again.
static bool lp_searching(int64_t now, bool found, bool allowed) {
    static int64_t begun; static unsigned seen; static bool resting;
    cpu_slow_on = lp_cfg.clock > 2 ? 2 : lp_cfg.clock;
    if (!begun || found || seen != dual.acq_pkts || hold.on) { begun = now; seen = dual.acq_pkts; }
    const bool rest = allowed && begun != now && lp_search_rest(&lp_cfg, (uint32_t)((now - begun) / 1000), robot.armed || robot.resume, robot_chip >= LP_HOT);
    if (rest && !resting) rx_rest();
    if (!rest && resting) rx_wake();
    return resting = rest;
}
#if CONFIG_IDF_TARGET_ESP32S3
// The radio off and on again, with the same two calls that Wi-Fi uses for its own pauses. Afterwards the receiver is set up as after a reply.
// Once per second a timer corrects the frequency generator's drift: not while it is off (linker option --wrap in CMakeLists.txt).
extern void phy_close_rf(void), phy_wakeup_init(void), __real_phy_param_track_tot(bool, bool);
static volatile bool radio_is_off; static gen_t gen = GEN_START; static int64_t gen_off_us; static int gen_slot_missed = -1; static meter_t meter;
void __wrap_phy_param_track_tot(bool wifi, bool ble) { if (!radio_is_off) __real_phy_param_track_tot(wifi, ble); }
static void radio_off(void) { radio_is_off = true; rom_pbus_workmode(); phy_close_rf(); }
static int radio_on(unsigned mhz) {             // returns how long it took, us
    const int64_t t = esp_timer_get_time(); phy_wakeup_init(); rx_wake();
    rx_ready = false; s3_skip_tune = true; prepare_rx(); s3_skip_tune = false; s3_quick_tune(mhz, 400);
    radio_is_off = false; return (int)(esp_timer_get_time() - t);
}
// Called while the receiver rests, before the wait for the next packet. ready: when the receiver must be on again.
static void gen_rest(int64_t ready) {
    if (lp_cfg.clock != 3 || !clean_fs4_now || !rx_resting) return;
    const bool armed = chan_armed || robot.armed;
    if (gen_slot_missed >= 0 && lp.sent == lp.done) {                 // how did the packet after the last time go?
        const bool good = lp.missed == (unsigned)gen_slot_missed; gen_slot_missed = -1;
        if (gen_result(&gen, good) && !armed && gen_trial(&gen)) { lp_cfg_t c = lp_cfg; c.clock = 2; lp_store(&c); esp_restart(); }      // does not work on this board: never again, and start clean
    }
    const met_result_t *r = &met_found; if (r->result == 2) return;
    if (!gen_trial(&gen) && !met_holds(r, lp_every(armed), tune.on ? combo.rx.denom : 0, rp->hz, &gen) && (armed || !gen_measuring || !met_off(&meter))) return;
    const int off = gen_off_time(&gen, armed, ready - esp_timer_get_time()); if (!off) return;
    const int64_t from = esp_timer_get_time(); radio_off(); elrs_wait_until(from + off); gen_off_us += esp_timer_get_time() - from;
    gen_woke(&gen, radio_on(elrs_tuned_mhz)); rx_rest(); gen_slot_missed = (int)(lp.missed & 0x7fffffff);
}
// Every 2 seconds, with the radio on: measure whether the mode is cooler on this board. Any interruption starts it again.
static void gen_measure(int64_t now, int temp) {
    static int64_t last; static int before; const met_result_t *r = &met_found; const bool armed = chan_armed || robot.armed, link = dual.locked && !probe;
    const int denom = tune.on ? combo.rx.denom : 0, low = lp_cfg.armed > 1 && lp_cfg.armed < lp_cfg.idle ? lp_cfg.armed : lp_cfg.idle; const bool holds = met_holds(r, low, denom, rp->hz, &gen);
    gen_measuring = lp_cfg.clock == 3 && !gen.ended && r->result != 2 && link && !armed && !gen_trial(&gen) && !holds;
    const int now_as = low << 8 | denom; if (!gen_measuring || now_as != before) { before = now_as; meter = (meter_t){0}; last = 0; }
    if (gen_measuring) {
        const int found = last ? met_step(&meter, temp, (int)((now - last + 500000) / 1000000)) : 0; last = now;
        if (found) { met_found.result = found > 0 ? 1 : 2; met_found.every = (uint8_t)low; met_found.denom = (uint8_t)denom; met_found.hz = (uint16_t)rp->hz; met_found.wake = (int32_t)gen.mean; met_store(); gen_measuring = false; }
    }
    met_done = gen_measuring ? met_percent(&meter) : 0;
    met_text = lp_cfg.clock != 3 ? "no" : gen.ended ? "ended" : met_found.result == 2 ? "not_cooler" : gen_measuring ? "measuring" : gen_trial(&gen) ? "trial" : holds ? "yes" : "waiting";
}
// The link was lost in the trial, right after a pause: the radio may not have come back. Not armed, so a restart is safe.
static void gen_check_lost(bool link) {
    static bool was; if (was && !link && gen_slot_missed >= 0 && gen_trial(&gen) && !gen.ended && !chan_armed && !robot.armed) { lp_cfg_t c = lp_cfg; c.clock = 2; lp_store(&c); esp_restart(); }
    was = link;
}
#else
static int64_t gen_off_us; static inline void gen_rest(int64_t ready) { (void)ready; } static inline void gen_check_lost(bool link) { (void)link; } static inline void gen_measure(int64_t now, int temp) { (void)now; (void)temp; }
#endif
// RBRF seconds: what does the frequency generator cost? It stays on between packets, and no datasheet gives its share. The receiver rests for that time, then the whole
// radio is off for the same time, then on again. The difference in temperature is what switching it off between packets could save. Then the board restarts,
// to be safe. Only without a link and not armed: nothing is received meanwhile.
#if CONFIG_IDF_TARGET_ESP32S3
static void lp_rf_phase(const char *name, int seconds) {
    for (int s = 0; s <= seconds; s++) { if (s % 10 == 0 || s == seconds) ELRS_REPLY("RBRF %s s=%d chip=%d\n", name, s, chip_temp()); vTaskDelay(pdMS_TO_TICKS(1000)); }
}
static bool lp_rf_test(int seconds) {
    if (robot.armed || robot.resume || (dual.locked && !probe) || seconds < 1 || seconds > 1800) return false;
    rx_rest(); lp_rf_phase("rest", seconds);
    radio_off(); lp_rf_phase("off", seconds);
    const int wake = radio_on(2436), chip = chip_temp();      // the sensor may not work while the radio is off; the board cools slowly, so this first value counts
    ELRS_REPLY("RBRF first chip=%d\n", chip);
    const bool pll = s3_pll_ok(); rx_rest(); lp_rf_phase("rest", seconds);
    ELRS_REPLY("RBRF done wake_us=%d pll=%s, restarting\n", wake, pll ? "ok" : "BAD"); vTaskDelay(pdMS_TO_TICKS(300)); esp_restart();
}
#else
static bool lp_rf_test(int seconds) { (void)seconds; return false; }
#endif
// One line per second for tools/heat_log.py. rx: percent of the time the receiver was on. dec: how busy the decoder was. slow: percent of the time at the slower clock. off: with the whole radio off. wake: us it needs to come back. missed: wanted but not received.
#if CONFIG_IDF_TARGET_ESP32S3
#define GEN_WAKE gen.wake
#else
#define GEN_WAKE 0
#endif
static void lp_log(int64_t now) {
    static int64_t next, last, rest0, slow0, off0; static uint64_t busy0; static unsigned good0, missed0, saved0, boosts0; static bool was;
    if (!lp_logging) { was = false; return; }
    if (was && now < next) return;
    const int64_t rest = rx_rest_us + (rx_resting ? now - rx_rest_at : 0), slow = cpu_slow_total();
    if (was) {
        const int64_t span = now - last; const bool link = dual.locked && !probe;
        ELRS_REPLY("RBL ms=%lld chip=%d state=%s link=%d hz=%d every=%d rx=%d dec=%d good=%u missed=%u slept=%u boosts=%u full=%d link_ms=%d tx=%u gap_us=%d frames=%u slow=%d reset=%d off=%d wake=%d gen=%s\n",
            (long long)(now / 1000), robot_chip, robot_text[robot.state], (int)link, rp->hz, lp_every(chan_armed || robot.armed),
            (int)(100 - (rest - rest0) * 100 / span), (int)((int64_t)(dual.busy_us - busy0) * 100 / span), lp.good - good0, lp.missed - missed0, lp.saved - saved0, lp.boosts - boosts0,
            (int)(link && lp_full(&lp, lp.last)), out_seen ? (int)(out_clock() - out_ms) : -1, combo.attempts, robot_late_max, robot_frames, (int)((slow - slow0) * 100 / span), (int)esp_reset_reason(),
            (int)((gen_off_us - off0) * 100 / span), GEN_WAKE, met_text);
        robot_late_max = 0;
    }
    was = true; last = now; next = now + 1000000; rest0 = rest; slow0 = slow; off0 = gen_off_us; busy0 = dual.busy_us; good0 = lp.good; missed0 = lp.missed; saved0 = lp.saved; boosts0 = lp.boosts;
}
