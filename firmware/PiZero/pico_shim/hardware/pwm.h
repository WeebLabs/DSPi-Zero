#pragma once

#include "pico.h"

// RP2350 PWM API, for Control Surfaces LED outputs, on z4/pwm_pi.c. Every pin has its own level,
// and all share one wrap and have fixed rates, so the divider and the slice enables go nowhere: a pin runs
// while its function is GPIO_FUNC_PWM.
//
// On the RP2350 pins 16 apart share an output, and DSPi refuses the second. Here none do, so each pair of
// pins has a slice to itself, leaving out slice 8, which DSPi keeps for its clock (SOFT_VCXO_PWM_SLICE).
#define NUM_PWM_SLICES 25u

static inline uint pwm_gpio_to_slice_num(uint gpio) {
    return gpio < 16u ? gpio >> 1u : (gpio >> 1u) + 1u;
}
static inline uint pwm_gpio_to_channel(uint gpio) {
    return gpio & 1u;
}

void pwm_set_wrap(uint slice_num, uint16_t wrap);
void pwm_set_clkdiv(uint slice_num, float divider);
void pwm_set_gpio_level(uint gpio, uint16_t level);
void pwm_set_enabled(uint slice_num, bool enabled);
