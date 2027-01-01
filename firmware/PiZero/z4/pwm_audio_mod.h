#pragma once

#include <stdbool.h>
#include <stdint.h>

// Stereo samples to the pulse widths of the Pi's PWM block: see pwm_audio_mod.c.

#define PWM_AUDIO_BEFORE 5u         // samples needed before the first frame
#define PWM_AUDIO_AFTER 6u          // and after the last
#define PWM_AUDIO_BLOCK 16u         // most frames a call
#define PWM_AUDIO_K_MAX 8u          // most pulses a frame: 4 or 8
#define PWM_AUDIO_STEPS 192u       // the PWM block's range: clocks a pulse
#define PWM_AUDIO_DEPTH 0.97f       // full scale; the rest is room for the shaped error

typedef struct {
    int32_t z[2][3];                // the noise shaper's state, in 1/2^20 steps
} pwm_audio_mod_t;

void pwm_audio_mod_reset(pwm_audio_mod_t *m);

// x[0] and x[1] are left and right, -0.5 to 0.5, with frame 0 at x[c][PWM_AUDIO_BEFORE]. Writes n frames of
// k left and right pairs, each the number of steps the pin is high (over PWM_AUDIO_STEPS is
// all of them), right first if swap is set.
void pwm_audio_mod_run(pwm_audio_mod_t *m, const float *const x[2], uint32_t n, uint32_t k, bool swap,
                       uint32_t *out);
