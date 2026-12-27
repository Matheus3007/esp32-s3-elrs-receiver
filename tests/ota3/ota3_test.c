// SPDX-License-Identifier: GPL-3.0-or-later
// Our 3.x support against the real ExpressLRS 3.5.5 transmitter code (elrs_ref.cpp): hop list, checksums, channels, SYNC, telemetry both ways, with losses.
#include <stdio.h>
#include <stdlib.h>
#include <stdbool.h>
#include "rates.h"
static void data_next(void);
#include "telemetry.h"
#include "channels.h"
static void data_next(void) {}
void ref_start(const uint8_t[6], int, int); const uint8_t *ref_hops(int *); void ref_rc(uint8_t, const uint32_t *, int, uint8_t, uint8_t[8]); void ref_sync(uint8_t, uint8_t, int, int, int, uint8_t, uint8_t[8]);
void ref_msp_put(uint8_t *, int); int ref_msp_busy(void); void ref_msp(uint8_t, uint8_t[8]); int ref_downlink(uint8_t, const uint8_t[8], int[4]); int ref_frame(uint8_t *);
static int failed; static void check(bool ok, const char *s) { printf("%s  %s\n", ok ? "ok    " : "FAILED", s); failed += !ok; }
// fhss_build() of elrs_cmd.h: taken out of that file by run.sh, so that the test runs the real lines
static uint8_t fhss_seq[240]; static uint32_t fhss_rng;
#include "fhss_part.h"

static uint32_t want[16];
static void stick_values(void) { for (int i = 0; i < 16; i++) want[i] = 172 + (uint32_t)rand() % 1640; if (rand() % 4 == 0) want[rand() % 16] = rand() & 1 ? 172 : 1811; if (rand() % 4 == 0) want[rand() % 16] = 992; }
static int away(int a, int b) { return abs(a - b); }

static void packets(bool hybrid, int ratio, const uint8_t uid[6], const elrs_rate_t *r) {
    rp = r; const int hop = 1 << r->hop, denom = ratio ? 256 >> ratio : 1; const unsigned base = ota_base16(uid[4], uid[5]) & 0x3FFF; char s[160];
    ref_start(uid, hybrid, hop); ota_u3 = uid[3]; ota_seven = ota_seven_bits(hybrid, ratio ? (unsigned)denom : 0);
    bool crc = true, neighbours = true, ours = true, chans = true; uint16_t ch[16] = {0}; int powers = 0;
    for (int slot = 0; slot < 4000; slot++) {
        uint8_t p[8]; if (slot % 64 == 0) stick_values();
        ref_rc((uint8_t)slot, want, denom, 5, p);
        const int init = elrs_ota4_solve_init(p); crc &= ota_fits(p[0], init, ota_init(base, 0, slot, hybrid, r->hop), base, true) && frame_crc(p, ota_init(base, 0, slot, hybrid, r->hop));
        ours &= ota_ours(p[0], init, base);
        if (!hybrid) for (int d = 1; d < hop; d++) neighbours &= !ota_fits(p[0], init, ota_init(base, 0, slot + d, hybrid, r->hop), base, true);
        const int power = channels_unpack(p, (uint8_t)slot, hybrid, ch); if (power >= 0) { powers++; chans &= power == 5; }
        for (int c = 0; c < 4; c++) chans &= away(ch[c], (int)want[c]) <= 2;
        chans &= (ch[4] > 992) == (want[4] > 992);
        if (slot % 64 == 63) for (int c = 5; c < 12; c++) { const int v = (int)want[c] < 191 ? 191 : want[c] > 1792 ? 1792 : (int)want[c]; chans &= away(ch[c], v) <= (hybrid ? c == 11 ? 110 : 330 : ota_seven ? 14 : 27); }
    }
    snprintf(s, sizeof s, "%d Hz %s 1:%-3d  checksums%s, channels%s", r->hz, hybrid ? "Hybrid" : "Wide  ", denom, hybrid ? "" : ", neighbour slots refused", hybrid || powers ? "" : " (no power)");
    check(crc && ours && neighbours && chans && (hybrid || powers), s);
}
static void sync_packets(const uint8_t uid[6]) {
    static const struct { int index, code; } rate[] = {{4, 29}, {6, 27}, {7, 24}, {9, 21}}; bool ok = true, foreign = true; const unsigned base = ota_base16(uid[4], uid[5]) & 0x3FFF;
    for (int k = 0; k < 4; k++) for (int ratio = 0; ratio < 8; ratio++) for (int hybrid = 0; hybrid < 2; hybrid++) for (int model = 0; model < 2; model++) {
        for (unsigned i = 0; i < sizeof elrs_rates / sizeof *elrs_rates; i++) if (elrs_rates[i].code == rate[k].code) rp = &elrs_rates[i];
        uint8_t p[8]; ref_start(uid, hybrid, 1 << rp->hop); ota_u3 = uid[3]; const int slot = 5 + rand() % 250, idx = rand() % 240; ref_sync((uint8_t)slot, (uint8_t)idx, hybrid, ratio, rate[k].index, model ? 7 : 255, p);
        const int init = elrs_ota4_solve_init(p); ok &= init == (int)base && ota_fits(p[0], init, 0x3fff, base, true) && !ota_ours(p[0], init, base);
        history_t h = {0}; record_frame(&h, p, slot, 1000, base, uid[4], uid[5], idx, -50, 20, 0);
        ok &= h.matched && h.match_count == 1 && h.hybrid == hybrid && h.denom == (ratio ? 256 >> ratio : 0) && h.model == (model ? 7 : 255);
        history_t o = {0}; ota_u3 ^= 1; record_frame(&o, p, slot, 1000, base, uid[4], uid[5], idx, -50, 20, 0); foreign &= !o.matched; ota_u3 ^= 1;
        history_t q = {0}; record_frame(&q, p, slot + 1, 1000, base, uid[4], uid[5], idx, -50, 20, 0); foreign &= !q.matched;
    }
    check(ok, "SYNC: rate, ratio, mode, model number"); check(foreign, "SYNC: other key or other slot refused");
}
// A whole link in slots: the real transmitter sends channels, SYNC and its own data, listens where it says, and loses packets both ways. Our side is record_frame(),
// prepare_stats(), prepare_data(); the choice between them follows combo.h.
static void link_run(const uint8_t uid[6], bool hybrid, int ratio, int loss, const elrs_rate_t *r) {
    rp = r; const int denom = 256 >> ratio; const unsigned base = ota_base16(uid[4], uid[5]) & 0x3FFF; ref_start(uid, hybrid, 1 << r->hop); ota_u3 = uid[3]; elrs_model = 255;
    history_t h = {0}; int state = 0; bool wait = false, told = false; uint8_t prev = 0; int64_t data_time = 0, stats_time = 0; int misses = 0, frames = 0, wrong = 0, refused = 0, reports = 0, msgs = 0, msg_wrong = 0; unsigned n = 0;
    const int slots = (loss ? 400000 : 120000); uint8_t text[20]; int number = 0; static uint8_t up[30]; int upn = 0; bool after_rc = false; ul_len = 0; data_len = 0;
    for (int slot = 0; slot < slots; slot++) {
        const int64_t t = 1000000 + (int64_t)slot * r->us; uint8_t p[8];
        if (slot % denom == 0 && slot) {                       // the transmitter listens
            if (!data_len) { memset(text, 0, sizeof text); n = 5 + (unsigned)rand() % 15; for (unsigned i = 0; i < n; i++) text[i] = (uint8_t)rand(); text[0] = (uint8_t)number; data_set(0x21, text, (int)n); }
            const int parts = data_parts(5); const bool news = h.ack_time > data_time;
            if (wait && news && h.dl_ack_valid && h.dl_ack != prev) { wait = false; misses = 0; if (state < parts - 1) state++; else { state = 0; number++; data_len = 0; } }
            if (wait && news && ++misses >= 8) { wait = false; state = 0; misses = 0; }
            if (!data_len) continue;
            bool stats = (wait && !news) || t - stats_time >= 1000000 || h.ul_confirm != told;
            uint8_t q[8]; if (!prepare_stats(&h, slot, t, base, q)) continue;
            if (!stats) { prepare_data(q, (unsigned)(state < parts - 1 ? state + 1 : 0), slot, base); prev = h.dl_ack; wait = true; data_time = t; } else { stats_time = t; told = h.ul_confirm; }
            if (rand() % 100 < loss) continue;
            int s[4]; const int got = ref_downlink((uint8_t)slot, q, s); refused += got != (stats ? 1 : 2); if (got == 1) { reports++; refused += s[0] != -50 || s[1] > 100 || s[2] != 20 || s[3] != 1; }
            uint8_t f[64]; if (ref_frame(f)) { frames++; const int len = f[1] + 2; if (len > 30 || crsf_crc8(f + 2, (unsigned)len - 3) != f[len - 1]) wrong++; }
            continue;
        }
        const int hop = slot >> r->hop, idx = hop % 240;
        if (!ref_msp_busy() && slot % 997 == 0) { upn = 11 + rand() % 19; for (int i = 0; i < upn; i++) up[i] = (uint8_t)rand(); ref_msp_put(up, upn); }
        if (idx % 80 == 0 && (slot & 3) == 1) ref_sync((uint8_t)slot, (uint8_t)idx, hybrid, ratio, r->code == 27 ? 6 : r->code == 29 ? 4 : r->code == 24 ? 7 : 9, 255, p);
        else if (ref_msp_busy() && after_rc) { after_rc = false; ref_msp((uint8_t)slot, p); }       // the transmitter alternates: a channel packet comes before each
        else { after_rc = true; if (slot % 100 == 0) stick_values(); ref_rc((uint8_t)slot, want, denom, 3, p); }
        if (rand() % 100 < loss) continue;
        record_frame(&h, p, slot, t, base, uid[4], uid[5], idx, -50, 20, 0);
        if (ul_len) { msgs++; if (ul_len < upn || memcmp(ul_msg, up, (size_t)upn)) msg_wrong++; ul_len = 0; }
    }
    char s[220]; snprintf(s, sizeof s, "link %d Hz %s 1:%d, %d %% lost: %d frames received (%d confirmed), %d damaged, %d replies refused, %d reports, %d messages from the radio, %d damaged", r->hz, hybrid ? "Hybrid" : "Wide", denom, loss, frames, number, wrong, refused, reports, msgs, msg_wrong);
    check(frames > 20 && abs(frames - number) <= (loss ? 1 + number / 20 : 1) && !wrong && !refused && reports > 5 && msgs > 5 && !msg_wrong, s);
}
int main(void) {
    srand(3); ota_ver = 3; bool hops = true; int sync = 0;
    for (int k = 0; k < 200; k++) { uint8_t uid[6]; for (int i = 0; i < 6; i++) uid[i] = (uint8_t)rand(); ref_start(uid, 0, 4); fhss_build(ota_seed(uid[2], uid[3], uid[4], uid[5])); hops &= !memcmp(ref_hops(&sync), fhss_seq, 240) && sync == ota_sync_channel(); }
    check(hops, "hop list of 200 keys, SYNC channel");
    const uint8_t uid[6] = {1, 2, 0xA7, 0x3C, 0x5E, 0x91};
    for (int r = 0; r < 6; r++) if (rate_ok(&elrs_rates[r])) for (int hybrid = 0; hybrid < 2; hybrid++) for (int ratio = 0; ratio < 8; ratio += r ? 3 : 1) packets(hybrid, ratio, uid, &elrs_rates[r]);
    sync_packets(uid);
    { const unsigned base = ota_base16(uid[4], uid[5]) & 0x3FFF; long hits = 0, mine = 0; const long n = 20000000; ota_seven = false;
      for (long i = 0; i < n; i++) { uint8_t p[8]; for (int k = 0; k < 8; k++) p[k] = (uint8_t)(rand() >> 7); const int init = elrs_ota4_solve_init(p); hits += ota_fits(p[0], init, ota_init(base, 0, 17, false, 2), base, true); mine += ota_ours(p[0], init, base); }
      char s[120]; snprintf(s, sizeof s, "noise: 1 of %ld accepted (14-bit checksum: 16384 at best); 1 of %ld keeps the search waiting", n / (hits ? hits : 1), n / (mine ? mine : 1)); check(n / (hits + 1) > 16384, s); }
    for (int hybrid = 0; hybrid < 2; hybrid++) for (int ratio = 3; ratio < 8; ratio++) { link_run(uid, hybrid, ratio, 0, &elrs_rates[0]); link_run(uid, hybrid, ratio, 20, &elrs_rates[0]); }
    link_run(uid, false, 5, 5, &elrs_rates[1]); link_run(uid, true, 6, 5, &elrs_rates[3]);
    ota_ver = 4; { const unsigned base = ota_base16(uid[4], uid[5]) & 0x3FFF; bool ok = ota_sync_channel() == 40 && base == ((((unsigned)uid[4] << 8 | uid[5]) ^ 0x400) & 0x3fff); for (int s = 0; s < 600; s++) ok &= ota_init(base, 0, s, false, 2) == (base ^ (s & 255)) && ota_init(base, 2, s, false, 2) == base; check(ok, "4.x: as before"); }
    printf(failed ? "%d FAILED\n" : "all passed\n", failed); return failed != 0;
}