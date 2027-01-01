#pragma once

#include <stdbool.h>
#include <stdint.h>

// The PWM block as a stereo output in step with the SMI: see pwm_audio_pi.c. Duties are in steps of
// PWM_AUDIO_STEPS, and words come in pairs, GPIO 12 or 18's first.
#define PWM_AUDIO_RING_FRAMES 128u      // a power of two; twice the composer's lead or more

typedef struct {
    uint32_t dma_channel;
    uint32_t starts;
    uint32_t start_words;       // how late the last start was, in SMI words (256 a frame)
    uint32_t retries;           // register writes that had to be repeated
    uint32_t failed;            // the last register that never took a write (offset << 24), and what it read
    uint32_t sta;               // PWM STA: errors stay set, bits 2 to 5, 8
} pwm_audio_status_t;

void pwm_audio_open(uint32_t pulses);       // pulses a frame, 4 or 8. Both pins low
void pwm_audio_pulses(uint32_t pulses);     // for a new rate; stops a stream
void pwm_audio_close(void);
void pwm_audio_hold(uint32_t duty);         // both pins at a steady duty; stops a stream
// Plays ring (PWM_AUDIO_RING_FRAMES frames of pairs, not cached) round and round, SMI frame f from ring frame
// f % PWM_AUDIO_RING_FRAMES as it leaves the SMI's pins. Until then the pins hold `duty`. Takes up to 3 frames.
void pwm_audio_start(const uint32_t *ring, uint32_t duty);
bool pwm_audio_in_step(void);               // streaming, and no clock change since the start
void pwm_audio_status(pwm_audio_status_t *out);
