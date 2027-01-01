#pragma once

// Interface between the UAC2 front end (main_z4.c) and DSPi's main loop (dspi_main.c).

#include <stdbool.h>
#include <stdint.h>

#include "pwm_audio_pi.h"
#include "update_drive.h"

// main_z4.c, called from DSPi's main.c through the macros in dspi_main.c
void z4_loop_begin(void);       // after core0_init(), before the first pass: brings USB up
void z4_loop_pass(void);        // the head of each pass
void z4_tud_task(void);
// Around each delivery of input audio. top_level marks the main loop's own delivery points, as against a
// loop inside a handler that waits for a fade.
void z4_delivery_begin(bool top_level);
void z4_delivery_end(void);
uint32_t z4_host_rate(void);    // the rate the host set on the UAC2 clock

// dspi_main.c
void z4_dspi_run(void);         // DSPi's main(); never returns
void z4_stream_restart(void);   // a host stream is starting: host rate, then a synchronized restart
// How often the I2S input's prefill drained the outputs and then started them together.
void z4_i2s_prefill_counts(uint32_t *drains, uint32_t *starts);

// pico_shim.c
uint32_t shim_output_clock(void);   // frames played at the output rate, from the SMI once it runs
void shim_smi_start(void);          // start every output on the SMI
void shim_smi_pins_poll(void);      // follow a BCK pin change
uint32_t shim_smi_snapshot(uint16_t *out, uint32_t n);  // bench: n composed frames, returns the first
void shim_pwm_compose(uint32_t frame, uint32_t n);      // the PWM slot's pulses, with the SMI's frames

typedef struct {
    pwm_audio_status_t hw;
    uint32_t running;       // bit 0 set up, 1 playing, 2 in step with the SMI; bits 8 up: DSPi's AUDIO_PWM_MODE_*
    uint32_t pins;          // left, and right << 8
    uint32_t pulses;        // a frame
    uint32_t underruns;     // frames
    uint32_t late;          // writes that came after the composer had read past them
    uint32_t cycles;        // CPU cycles in the composer, wrapping
} pwm_out_status_t;
void shim_pwm_status(pwm_out_status_t *out, bool mark);
