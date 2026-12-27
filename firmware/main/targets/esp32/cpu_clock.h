// SPDX-License-Identifier: GPL-3.0-or-later
// ESP32-S3: 80 MHz instead of 240 while both cores wait and the receiver rests (RBLOW, fourth number). Explained in LOW_POWER.md.
// Only the divider behind the PLL changes, in one register write. The core voltage stays at the 240 MHz level, so going back up needs no waiting, and
// the 80 MHz bus clock of USB, the motor signals and the radio does not change. Both cores share this clock: whoever wakes first sets it back.
// Not during a recording, so that nothing switches while the radio listens, and never while a core works: the transmitter counts CPU cycles.
#pragma once
#if CONFIG_IDF_TARGET_ESP32S3
#include "soc/system_reg.h"
#include "esp_rom_sys.h"
static volatile bool cpu_slow_on;                                     // the setting
static portMUX_TYPE cpu_mux = portMUX_INITIALIZER_UNLOCKED;
static uint8_t cpu_waits; static bool cpu_slow; static int64_t cpu_slow_at, cpu_slow_us;        // cpu_waits: one bit per core
static void cpu_wait(int core, bool waits) {
    portENTER_CRITICAL(&cpu_mux);
    if (waits) cpu_waits |= 1 << core; else cpu_waits &= ~(1 << core);
    const bool slow = cpu_slow_on && cpu_waits == 3;
    if (slow != cpu_slow) {
        const int64_t now = esp_timer_get_time();
        REG_SET_FIELD(SYSTEM_CPU_PER_CONF_REG, SYSTEM_CPUPERIOD_SEL, slow ? 0 : 2); esp_rom_set_cpu_ticks_per_us(slow ? 80 : 240);
        if (slow) cpu_slow_at = now; else cpu_slow_us += now - cpu_slow_at;
        cpu_slow = slow;
    }
    portEXIT_CRITICAL(&cpu_mux);
}
static int64_t cpu_slow_total(void) {
    portENTER_CRITICAL(&cpu_mux); const int64_t t = cpu_slow_us + (cpu_slow ? esp_timer_get_time() - cpu_slow_at : 0); portEXIT_CRITICAL(&cpu_mux); return t;
}
#else
static bool cpu_slow_on;
static inline void cpu_wait(int core, bool waits) { (void)core; (void)waits; }
static inline int64_t cpu_slow_total(void) { return 0; }
#endif
