// SPDX-License-Identifier: GPL-3.0-or-later
// ReBot's motor logic: arming, failsafe, mixing, DShot values, ESC telemetry. gcc -I../firmware/main/targets/esp32 robot_test.c && ./a.out
#include <stdio.h>
#include <stdlib.h>
#include "robot.h"
static int failed;
static void check(bool ok, const char *what) { printf("%s  %s\n", ok ? "ok    " : "FAILED", what); failed += !ok; }
static robot_cfg_t cfg = ROBOT_DEFAULTS; static robot_t r; static uint16_t us[16]; static uint32_t pkt;
static void sticks(int steer, int throttle, int weapon) { for (int i = 0; i < 16; i++) us[i] = 1500; us[0] = (uint16_t)steer; us[1] = (uint16_t)throttle; us[2] = (uint16_t)weapon; }
static void run(bool link, bool arm, int packets) { for (int i = 0; i < packets; i++) { if (link) pkt++; const robot_in_t in = {link, arm, pkt, us}; robot_step(&cfg, &r, &in); robot_step(&cfg, &r, &in); } }       // twice as many steps as packets
static bool stopped(void) { return !(r.out[0] | r.out[1] | r.out[2] | r.out[3]); }
static void ready(void) { memset(&r, 0, sizeof r); cfg = (robot_cfg_t)ROBOT_DEFAULTS; sticks(1500, 1500, 1000); run(true, false, 5); run(true, true, 5); }
int main(void) {
    // arming
    memset(&r, 0, sizeof r); sticks(1500, 2000, 2000); run(false, false, 10); check(stopped() && r.state == ROBOT_NO_LINK, "no link: stopped");
    run(true, true, 500); check(stopped() && r.state == ROBOT_SWITCH_NOT_SEEN_OFF, "power-on with the switch on: never arms");
    run(true, false, 5); check(stopped() && r.state == ROBOT_SAFE, "switch off: safe");
    run(true, true, 50); check(stopped() && r.state == ROBOT_STICKS, "sticks away from rest: does not arm");
    sticks(1500, 1500, 2000); run(true, true, 50); check(stopped(), "weapon stick up: does not arm");
    sticks(1500, 1500, 1000); run(true, true, 1); check(r.armed && stopped(), "sticks at rest: armed, still stopped");
    // drives
    sticks(1500, 2000, 1000); run(true, true, 1); check(r.out[1] == 1047 && r.out[3] == 1047 && !r.out[0] && !r.out[2], "full ahead: 1047 on ESC 2 and 4 only");
    sticks(1500, 1000, 1000); run(true, true, 1); check(r.out[1] == 2047 && r.out[3] == 2047, "full back: 2047");
    sticks(2000, 1500, 1000); run(true, true, 1); check(r.out[1] == 1047 && r.out[3] == 2047, "steer: opposite directions");
    sticks(1515, 1490, 1000); run(true, true, 1); check(stopped(), "small stick errors: stopped");
    sticks(2000, 2000, 1000); run(true, true, 1); check(r.out[1] == 1047 && r.out[3] == 0, "ahead and steer: the turn is kept");
    cfg.rev_right = 1; sticks(1500, 2000, 1000); run(true, true, 1); check(r.out[1] == 1047 && r.out[3] == 2047, "one drive reversed"); cfg.rev_right = 0;
    cfg.drive_max = 50; run(true, true, 1); check(r.out[1] == 548, "drive limited to 50 %"); cfg.drive_max = 100;
    // weapon
    sticks(1500, 1500, 2000); run(true, true, 1); check(r.out[0] == 2047 && !r.out[1] && !r.out[2] && !r.out[3], "full weapon: 2047 on ESC 1, ESC 3 stays 0");
    sticks(1500, 1500, 1045); run(true, true, 1); check(r.out[0] >= 48 && r.out[0] < 100, "weapon starts slowly");
    // failsafe
    ready(); sticks(1500, 2000, 1800); run(true, true, 1); check(!stopped(), "running");
    run(false, true, 1); check(stopped(), "link lost: all stopped in the same step");
    run(true, true, 2); check(stopped(), "link back: two packets are not enough");
    run(true, true, 2); check(r.out[1] == 1047 && !r.out[0] && r.state == ROBOT_WEAPON_WAIT, "link back: drives work, the weapon waits");
    sticks(1500, 2000, 1000); run(true, true, 1); sticks(1500, 2000, 1800); run(true, true, 1); check(r.out[0] > 48, "weapon again after its stick was at zero");
    run(false, false, 1); run(true, false, 3); check(stopped() && !r.resume, "link lost, then switch off: safe"); run(true, true, 5); check(stopped() && r.state == ROBOT_STICKS, "and arming needs the sticks at rest again");
    ready(); sticks(1500, 2000, 1800); run(true, true, 1); run(true, false, 1); check(!stopped(), "one false packet does not disarm"); run(true, false, 1); check(stopped(), "two do");
    ready(); run(true, false, 5); run(true, true, 1); run(true, false, 5); check(!r.armed, "one false packet does not arm");
    { ready(); run(true, false, 5); pkt++; const robot_in_t in = {true, true, pkt, us}; for (int i = 0; i < 1000; i++) robot_step(&cfg, &r, &in); check(!r.armed, "the same packet seen 1000 times counts once"); }
    // settings
    robot_cfg_t bad = ROBOT_DEFAULTS; bad.left = 1; bool all = !robot_cfg_ok(&bad); bad = (robot_cfg_t)ROBOT_DEFAULTS; bad.spin = 2; all &= !robot_cfg_ok(&bad); bad = (robot_cfg_t)ROBOT_DEFAULTS; bad.right = 2; all &= !robot_cfg_ok(&bad);
    bad = (robot_cfg_t)ROBOT_DEFAULTS; bad.weapon = 6; all &= !robot_cfg_ok(&bad); check(all && robot_cfg_ok(&cfg), "drive and weapon ESCs cannot be mixed up");
    ready(); cfg.spin = 2; sticks(1500, 2000, 2000); run(true, true, 5); check(stopped() && !r.armed, "bad settings: stopped"); cfg = (robot_cfg_t)ROBOT_DEFAULTS;
    // anything at all: invariants
    { bool ok = true; memset(&r, 0, sizeof r); srand(1); bool link = false, arm = false;
      for (long i = 0; i < 3000000; i++) {
          if (rand() % 50 == 0) link = rand() % 4; if (rand() % 50 == 0) arm = rand() % 3; if (rand() % 20 == 0) sticks(rand() % 65536, 900 + rand() % 1200, rand() % 3 ? 1000 : rand() % 65536);
          if (rand() % 2) pkt++; const robot_in_t in = {link, arm, pkt, us}; robot_step(&cfg, &r, &in);
          for (int k = 0; k < 4; k++) ok &= r.out[k] == 0 || (r.out[k] >= 48 && r.out[k] <= 2047);       // 1 to 47 are commands, among them "save" and "reverse"
          ok &= r.out[2] == 0 && ((link && r.armed) || stopped()) && (!r.armed || r.seen_off);
      } check(ok, "3 million random steps: no command values, spare weapon 0, stopped whenever not armed"); }
    // DShot frames: checksum as AM32 calculates it
    { bool ok = true; for (int v = 0; v < 2048; v++) for (int t = 0; t < 2; t++) { const uint16_t f = dshot_frame((uint16_t)v, t); const int c = (f >> 12 ^ f >> 8 ^ f >> 4) & 15; ok &= f >> 5 == v && (f >> 4 & 1) == t && c == (f & 15); } check(ok, "DShot frames"); check(dshot_frame(1046, false) == 0x82C6, "DShot 1046 = 0x82C6"); }
    // ESC telemetry
    { uint8_t p[10] = {41, 2520 >> 8, 2520 & 255, 0, 150, 0, 12, 0, 70, 0}; p[9] = kiss_crc(p, 9); esc_info_t e[4] = {0}; check(kiss_read(p, 10, &e[1]) && e[1].temp == 41 && e[1].volt == 2520 && robot_rpm(e[1].erpm, 14) == 1000, "KISS frame: 41 C, 25.20 V, 1000 rpm");
      p[3] ^= 1; check(!kiss_read(p, 10, &e[0]) && !kiss_read(p, 9, &e[0]), "damaged or short frame refused"); memset(p, 0, 10); check(!kiss_read(p, 10, &e[0]), "all zeros refused");
      uint8_t b[16]; check(crsf_battery(e, 6, b) == 8 && (b[0] << 8 | b[1]) == 252 && b[7] == 84, "battery frame: 25.2 V, 84 %"); check(crsf_rpm(e, &cfg, b) == 13 && (b[4] << 16 | b[5] << 8 | b[6]) == 1000, "RPM frame"); check(crsf_temp(e, 55, b) == 11 && (b[1] << 8 | b[2]) == 550 && (b[5] << 8 | b[6]) == 410, "temperature frame"); }
    printf(failed ? "%d FAILED\n" : "all passed\n", failed); return failed != 0;
}
