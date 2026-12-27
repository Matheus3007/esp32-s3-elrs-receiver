// SPDX-License-Identifier: GPL-3.0-or-later
// The slower clock (cpu_clock.h) with made-up registers: random waiting and working of both cores, and the setting changing at any time.
// gcc -Iclock_stub -I../firmware/main/targets/esp32 clock_test.c && ./a.out
#include <stdbool.h>
#include <stdint.h>
#include <stdio.h>
#include <stdlib.h>
#define CONFIG_IDF_TARGET_ESP32S3 1
enum { SYSTEM_CPU_PER_CONF_REG, SYSTEM_SYSCLK_CONF_REG, SYSTEM_CPUPERIOD_SEL, SYSTEM_SOC_CLK_SEL };
static int period = 2, source = 1, ticks = 240, locked, writes; static int64_t now;
#define REG_SET_FIELD(r, f, v) (writes++, *((f) == SYSTEM_CPUPERIOD_SEL ? &period : &source) = (v))
#define portMUX_TYPE int
#define portMUX_INITIALIZER_UNLOCKED 0
#define portENTER_CRITICAL(m) ((void)(m), locked++)
#define portEXIT_CRITICAL(m) ((void)(m), locked--)
static int64_t esp_timer_get_time(void) { return now; }
static void esp_rom_set_cpu_ticks_per_us(int t) { ticks = t; }
#include "cpu_clock.h"
static int mhz(void) { return source == 0 ? 40 : period == 0 ? 80 : period == 2 ? 240 : -1; }
int main(void) {
    bool work = true, wait = true, tick = true, count = true, once = true; int64_t slow = 0; bool w[2] = {0}; int n[3] = {0}; srand(3);
    for (int i = 0; i < 2000000; i++) {
        const int d = rand() % 300, before = mhz(); now += d; if (before != 240) slow += d;
        if (rand() % 1000 == 0) cpu_slow_on = (uint8_t)(rand() % 3);
        const int c = rand() & 1; w[c] = rand() & 1; const int was = writes; cpu_wait(c, w[c]);
        const int want = w[0] && w[1] ? cpu_slow_on == 2 ? 40 : cpu_slow_on ? 80 : 240 : 240;
        if (!(w[0] && w[1])) work &= mhz() == 240; wait &= mhz() == want; tick &= ticks == mhz() && !locked; count &= cpu_slow_total() == slow; if (before == mhz()) once &= writes == was;
        n[mhz() == 40 ? 2 : mhz() == 80]++;
    }
    const struct { bool ok; const char *what; } r[] = {{work, "a working core always has 240 MHz"}, {wait, "both waiting: the clock that was chosen, also right after the setting changes"}, {tick, "the delay constant always matches the clock"},
        {count, "the time at the slower clock adds up"}, {once, "nothing is written when nothing changes"}, {n[0] > 1000 && n[1] > 1000 && n[2] > 1000, "all three clocks were used"}};
    int failed = 0; for (unsigned i = 0; i < sizeof r / sizeof *r; i++) { printf("%s  %s\n", r[i].ok ? "ok    " : "FAILED", r[i].what); failed += !r[i].ok; }
    return failed != 0;
}
