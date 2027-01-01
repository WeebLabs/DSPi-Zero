#pragma once

#include "pico.h"

// RP2350 watchdog API. Nothing counts down here, so enabling and updating do nothing. watchdog_reboot()
// resets the Pi, which never looks like a watchdog reset to DSPi, and its scratch registers are RAM that
// does not last through it.
typedef struct {
    volatile uint32_t ctrl, load, reason, scratch[8];
} watchdog_hw_t;

extern watchdog_hw_t pico_shim_watchdog_hw;
#define watchdog_hw (&pico_shim_watchdog_hw)

static inline void watchdog_enable(uint32_t delay_ms, bool pause_on_debug) {
    (void)delay_ms, (void)pause_on_debug;
}
static inline void watchdog_update(void) {}
static inline bool watchdog_caused_reboot(void) {
    return false;
}
static inline bool watchdog_enable_caused_reboot(void) {
    return false;
}
void watchdog_reboot(uint32_t pc, uint32_t sp, uint32_t delay_ms);
