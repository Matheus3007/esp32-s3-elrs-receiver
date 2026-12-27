// SPDX-License-Identifier: GPL-3.0-or-later
// ReBot: from the stick values to four DShot values. No hardware in here: also builds on a PC (tests/robot_test.c).
//
// ESC 2 and 4 are the drives (AM32, 3D mode ON):   0 stop, 48 to 1047 one way, 1048 to 2047 the other way.
// ESC 1 and 3 are the weapons (3D mode OFF):       0 stop, 48 to 2047 forward. One is driven, the other always gets 0.
// A drive value sent to a weapon ESC would be up to full throttle, so robot_cfg_ok() never lets the two kinds be mixed up.
//
// Rules:
// - The first arming after power-on needs a link, the arm switch seen OFF once, then ON, both drive sticks centred and the weapon stick at zero.
// - Switch off (two packets in a row) or link lost: every motor gets 0 at once.
// - The link comes back with the switch still ON: the drives work again at once. The weapon stays off until its stick has been at zero.
#pragma once
#include <stdbool.h>
#include <stdint.h>
#include <string.h>

typedef struct {
    uint8_t steer, throttle, weapon;            // channel numbers from 1. The arm switch is always channel 5: only that one is in every packet
    uint8_t rev_steer, rev_throttle, rev_left, rev_right;
    uint8_t left, right, spin;                  // ESC numbers from 1
    uint8_t drive_max, weapon_max;              // percent
    uint8_t drive_poles, weapon_poles;          // magnets, only for the RPM shown on the radio
} robot_cfg_t;
#define ROBOT_DEFAULTS {.steer = 1, .throttle = 2, .weapon = 3, .left = 2, .right = 4, .spin = 1, .drive_max = 100, .weapon_max = 100, .drive_poles = 14, .weapon_poles = 14}

enum { ROBOT_ARMED, ROBOT_WEAPON_WAIT, ROBOT_NO_LINK, ROBOT_SWITCH_NOT_SEEN_OFF, ROBOT_SAFE, ROBOT_STICKS };
static const char *const robot_text[] = {"ARM", "ARM W0", "NOLINK", "SW OFF 1ST", "SAFE", "STICKS"};
typedef struct { bool armed, resume, seen_off, weapon_ok; uint8_t on, off, state; uint32_t packet; uint16_t out[4]; } robot_t;
typedef struct { bool link, arm; uint32_t packet; const uint16_t *us; } robot_in_t;        // packet: counts up with every packet. us: pulse lengths of channels 1 to 16

static bool robot_cfg_ok(const robot_cfg_t *c) {
    const uint8_t ch[3] = {c->steer, c->throttle, c->weapon};
    for (int i = 0; i < 3; i++) if (ch[i] < 1 || ch[i] > 4) return false;       // 1 to 4 are in every packet; the others come in turns
    return ch[0] != ch[1] && ch[0] != ch[2] && ch[1] != ch[2] && (c->left == 2 || c->left == 4) && (c->right == 2 || c->right == 4) && c->left != c->right &&
           (c->spin == 1 || c->spin == 3) && c->drive_max <= 100 && c->weapon_max <= 100 && c->drive_poles >= 2 && c->weapon_poles >= 2;
}
static uint16_t dshot_frame(uint16_t value, bool telemetry) {
    const uint16_t v = (uint16_t)((value & 2047) << 1 | telemetry);
    return (uint16_t)(v << 4 | ((v ^ v >> 4 ^ v >> 8) & 15));
}
static float robot_stick(uint16_t us, bool reverse) { const float v = ((int)us - 1500) / 500.f, c = v > 1 ? 1 : v < -1 ? -1 : v; return reverse ? -c : c; }
static float robot_dead(float v, float d) { return v > d ? (v - d) / (1 - d) : v < -d ? (v + d) / (1 - d) : 0; }
static uint16_t robot_drive(float v, unsigned max) {          // 3D: -1 to 1
    const float a = (v < 0 ? -v : v) * max / 100.f; const int n = (int)(a * 999 + .5f);
    return n <= 0 ? 0 : (uint16_t)((v > 0 ? 48 : 1048) + (n > 999 ? 999 : n));
}
static void robot_step(const robot_cfg_t *c, robot_t *r, const robot_in_t *in) {
    memset(r->out, 0, sizeof r->out);
    if (!robot_cfg_ok(c)) { r->armed = false; r->state = ROBOT_SAFE; return; }
    if (!in->link) {
        if (r->armed) r->resume = true;
        r->armed = r->weapon_ok = false; r->on = r->off = 0; r->state = ROBOT_NO_LINK; return;
    }
    if (in->packet != r->packet) {              // one packet in thousands can be noise that fits its checksum: one alone never arms or disarms
        r->packet = in->packet;
        if (in->arm) { r->off = 0; if (r->on < 200) r->on++; } else { r->on = 0; if (r->off < 200) r->off++; }
    }
    if (r->off >= 2) { r->seen_off = true; r->armed = r->resume = r->weapon_ok = false; }
    const float t = robot_dead(robot_stick(in->us[c->throttle - 1], c->rev_throttle), .04f), s = robot_dead(robot_stick(in->us[c->steer - 1], c->rev_steer), .04f);
    float w = ((int)in->us[c->weapon - 1] - 1000) / 1000.f; w = w > 1 ? 1 : w; const bool zero = w < .04f;
    if (!r->armed) {
        if (!r->seen_off) r->state = ROBOT_SWITCH_NOT_SEEN_OFF;
        else if (r->on < 3) r->state = ROBOT_SAFE;
        else if (!r->resume && (!zero || t > .06f || t < -.06f || s > .06f || s < -.06f)) r->state = ROBOT_STICKS;
        else { r->armed = true; r->resume = false; }
        if (!r->armed) return;
    }
    if (zero) r->weapon_ok = true;
    r->state = r->weapon_ok ? ROBOT_ARMED : ROBOT_WEAPON_WAIT;
    float left = t + s, right = t - s; const float a = left < 0 ? -left : left, b = right < 0 ? -right : right, m = a > b ? a : b;
    if (m > 1) { left /= m; right /= m; }       // keeps the turn when both are at the limit
    r->out[c->left - 1] = robot_drive(c->rev_left ? -left : left, c->drive_max);
    r->out[c->right - 1] = robot_drive(c->rev_right ? -right : right, c->drive_max);
    if (r->weapon_ok && !zero) { const int n = (int)((w - .04f) / .96f * c->weapon_max / 100.f * 1999 + .5f); r->out[c->spin - 1] = (uint16_t)(48 + (n > 1999 ? 1999 : n)); }
}

// The ESC's answer on the T wire (KISS format, 115200 baud): one ESC is asked with the telemetry bit of its DShot frame.
typedef struct { bool ok; int8_t temp; uint16_t volt, amp, mah, erpm; } esc_info_t;       // C, 10 mV, 10 mA, mAh, 100 electrical RPM
static uint8_t kiss_crc(const uint8_t *p, int n) { uint8_t c = 0; while (n--) { c ^= *p++; for (int i = 0; i < 8; i++) c = c & 128 ? (uint8_t)(c << 1 ^ 7) : (uint8_t)(c << 1); } return c; }
static bool kiss_read(const uint8_t *p, int n, esc_info_t *e) {
    if (n != 10 || kiss_crc(p, 9) != p[9]) return false;
    bool any = false; for (int i = 0; i < 10; i++) any |= p[i] != 0;          // a wire stuck at 0 has a correct checksum too
    if (!any) return false;
    *e = (esc_info_t){true, (int8_t)p[0], (uint16_t)(p[1] << 8 | p[2]), (uint16_t)(p[3] << 8 | p[4]), (uint16_t)(p[5] << 8 | p[6]), (uint16_t)(p[7] << 8 | p[8])};
    return true;
}
static int robot_rpm(uint16_t erpm, unsigned poles) { return (int)(erpm * 100u / (poles / 2)); }

// Contents of the CRSF frames for the radio. Return the length.
static int crsf_battery(const esc_info_t e[4], int cells, uint8_t *b) {
    int volt = 0, amp = 0, mah = 0;
    for (int k = 0; k < 4; k++) if (e[k].ok) { if (e[k].volt > volt) volt = e[k].volt; amp += e[k].amp; mah += e[k].mah; }
    const int cell = volt * 10 / cells, percent = cell <= 3400 ? 0 : cell >= 4350 ? 100 : (cell - 3400) * 100 / 950;       // mV per cell, a straight line: only a hint
    volt = (volt + 5) / 10; amp = (amp + 5) / 10;
    b[0] = (uint8_t)(volt >> 8); b[1] = (uint8_t)volt; b[2] = (uint8_t)(amp >> 8); b[3] = (uint8_t)amp; b[4] = (uint8_t)(mah >> 16); b[5] = (uint8_t)(mah >> 8); b[6] = (uint8_t)mah; b[7] = (uint8_t)percent;
    return 8;
}
static int crsf_rpm(const esc_info_t e[4], const robot_cfg_t *c, uint8_t *b) {       // type 0x0C
    b[0] = 0;
    for (int k = 0; k < 4; k++) { const int r = e[k].ok ? robot_rpm(e[k].erpm, k & 1 ? c->drive_poles : c->weapon_poles) : 0; b[1 + 3 * k] = (uint8_t)(r >> 16); b[2 + 3 * k] = (uint8_t)(r >> 8); b[3 + 3 * k] = (uint8_t)r; }
    return 13;
}
static int crsf_temp(const esc_info_t e[4], int chip, uint8_t *b) {       // type 0x0D, 0.1 C: the chip first, then ESC 1 to 4
    b[0] = 0;
    for (int k = 0; k < 5; k++) { const int t = 10 * (!k ? chip : e[k - 1].ok ? e[k - 1].temp : 0); b[1 + 2 * k] = (uint8_t)(t >> 8); b[2 + 2 * k] = (uint8_t)t; }
    return 11;
}
