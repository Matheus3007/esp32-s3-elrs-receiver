// SPDX-License-Identifier: GPL-3.0-or-later
// A robot in a small arena: how much of each packet must be recorded, and down to which signal is half of it enough? 250 Hz, generated packets with noise,
// decoded with the plain C decoder of the classic ESP32: the ESP32-S3's own needs its vector instructions. Same recording, same first half of the packet.
// gcc -O2 -ffast-math -I../firmware-classic/main/elrs -I../firmware-classic/main/targets/esp32 range_test.c ../firmware-classic/main/elrs/elrs_lora.c -lm && ./a.out
#include <math.h>
#include <stdbool.h>
#include <stdint.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include "elrs_lora.h"
#include "rates.h"
#include "telemetry.h"
enum { FULL = 16380, TFIX = -64, TRIES = 300 };
static const double AIM = 216.6e-6, T = 64 / 812500., NOISE_DBM = -103;       // recording start after the SFD; one symbol; the board's noise in one channel (CHAN_NOISE - CHAN_ZERO in clean_blank.h)
static uint64_t rs = 88172645463325252ull; static int failed;
static void check(bool ok, const char *what) { printf("%s  %s\n", ok ? "ok    " : "FAILED", what); failed += !ok; }
static double uni(void) { rs ^= rs << 13; rs ^= rs >> 7; rs ^= rs << 17; return (double)(rs * 2685821657736338717ull >> 11) / 9007199254740992.; }
static float gauss[65536];
static int8_t iq[2 * FULL];
static double success(double snr, int n, double cfo, double burst) {        // n: samples recorded at 16 MS/s
    int good = 0; const elrs_lora_cfg_t cfg = {6, 8, 8, false, 0, 0, false}; const double amp = pow(10, snr / 20) * sqrt(2 * .05078);
    const double scale = 90 / (4 + amp * 1.5) < 20 ? 90 / (4 + amp * 1.5) : 20;       // as the gain control would
    for (int k = 0; k < TRIES; k++) {
        uint8_t p[8], code[40]; for (int b = 0; b < 8; b++) p[b] = (uint8_t)(uni() * 256);
        code[0] = code[1] = 1; const int syms = 2 + encode_li_any(p, code + 2, 6, 8); double ph = uni(); const double jitter = (uni() - .5) * 4e-6;
        const double b0 = uni() < burst ? uni() * 1e-3 : 1, bl = amp * 5.6 / sqrt(2 * .05078);
        memset(iq, 0, sizeof iq);
        for (int i = 0; i < n; i++) {
            const double t = AIM + jitter + i / 16e6; double f = .5 - (t / T - floor(t / T));
            if (t >= 2.25 * T) { const double s = t / T - 2.25; const int c = (int)s; double u = s - c + (c < syms ? code[c] : 0) / 64.; f = u - floor(u) - .5; }
            ph += (f * 812500 + cfo) / 16e6; const uint64_t r = rs = rs * 6364136223846793005ull + 1442695040888963407ull;
            double x = amp * cos(2 * M_PI * ph) + gauss[r >> 48], y = amp * sin(2 * M_PI * ph) + gauss[r >> 32 & 65535];
            if (i / 16e6 >= b0 && i / 16e6 < b0 + 40e-6) { x += bl * gauss[r >> 16 & 65535]; y += bl * gauss[(r >> 40) & 65535]; }
            x *= scale; y *= -scale; iq[2 * i] = (int8_t)(x > 127 ? 127 : x < -127 ? -127 : lrint(x)); iq[2 * i + 1] = (int8_t)(y > 127 ? 127 : y < -127 ? -127 : lrint(y));
        }
        elrs_lora_decode_t d = {0}; good += elrs_lora_decode_timed(iq, FULL, 0, &cfg, TFIX, 72, &d, NULL) == 1 && !memcmp(d.payload, p, 8);
    }
    return 100. * good / TRIES;
}
int main(void) {
    for (int i = 0; i < 65536; i++) gauss[i] = (float)(sqrt(-2 * log(uni() + 1e-300)) * cos(2 * M_PI * uni()));
    printf("How much of a packet is needed, at a signal 25 dB above the noise. 64 data bits at 6 bits per symbol: 11 symbols, %.0f us.\n", 11 * T * 1e6);
    double at[16] = {0}; for (int s = 7; s <= 13; s++) { const int n = s == 13 ? FULL : (int)(s * T * 16e6); at[s] = success(25, n, 15e3, 0); printf("        %2d symbols, %4d us: %5.1f %% of the packets\n", s, n / 16, at[s]); }
    check(at[13] > 99.5, "a half recording (1024 us: 2 symbols to find the time, 11 of data) is enough"); check(at[11] < 50, "FLOOR: 12 of these 13 symbols are needed, so a recording can never be more than 8 % shorter");
    printf("Half recordings against the signal. %% of the packets received; signal over noise in the channel.\n        dB      :"); static const double lv[] = {-8, -6, -4, -2, 0, 3, 6, 11, 17, 25}; enum { L = sizeof lv / sizeof *lv };
    for (int i = 0; i < L; i++) printf(" %5.0f", lv[i]); printf("\n        dBm     :"); for (int i = 0; i < L; i++) printf(" %5.0f", NOISE_DBM + lv[i]);
    double plain[L], shifted[L], burst[L]; printf("\n        plain   :"); for (int i = 0; i < L; i++) printf(" %5.1f", plain[i] = success(lv[i], FULL, 15e3, 0));
    printf("\n        +60 kHz :"); for (int i = 0; i < L; i++) printf(" %5.1f", shifted[i] = success(lv[i], FULL, 60e3, 0));
    printf("\n        Wi-Fi   : (a burst of 40 us, 15 dB stronger, in every second packet)\n                 "); for (int i = 0; i < L; i++) printf(" %5.1f", burst[i] = success(lv[i], FULL, 15e3, .5)); printf("\n");
    check(plain[7] > 99.5 && shifted[7] > 99.5, "at -92 dBm half recordings lose nothing: the limit can go from -78 to -90 dBm");
    // the arena: free space, then what the robot's body, a bad antenna angle and reflections may take
    printf("Signal at the robot, radio at 10 mW (its usual lowest settings are 10 and 25):\n"); double worst = 0;
    for (int m = 1; m <= 4; m++) { const double free = 10 - (20 * log10(m) + 20 * log10(2440) - 27.55); printf("        %d m: %4.0f dBm in the open, %4.0f dBm with 40 dB of losses\n", m, free, free - 40); worst = free - 40; }
    check(worst > -90, "within 4 m even 40 dB of losses keep the signal above -90 dBm");
    printf(failed ? "%d FAILED\n" : "all passed\n", failed); return failed != 0;
}
