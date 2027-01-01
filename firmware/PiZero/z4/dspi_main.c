// DSPi's main.c, compiled unchanged into this image: start-up (core0_init), the pipeline reset, and the
// main loop with every deferred handler. The macros below redirect the few calls that mean something else
// on the Pi; each is a call main.c makes and nothing here edits its text. main_z4.c starts it
// (z4_dspi_run) and its loop never returns.

#include <stdio.h>
#include <string.h>

#include "pico/stdlib.h"
#include "pico/multicore.h"
#include "pico/unique_id.h"
#include "pico/binary_info.h"
#include "pico/audio_i2s_multi.h"
#include "pico/audio_pwm_multi.h"
#include "pico/audio_spdif.h"
#include "hardware/clocks.h"
#include "hardware/dma.h"
#include "hardware/gpio.h"
#include "hardware/irq.h"
#include "hardware/structs/bus_ctrl.h"
#include "hardware/sync.h"
#include "hardware/timer.h"
#include "hardware/vreg.h"
#include "hardware/watchdog.h"

#include "tusb.h"

#include "config.h"
#include "audio_input.h"
#include "audio_pipeline.h"
#include "control_surfaces.h"
#include "dac_hw_mute.h"
#include "i2c_control.h"
#include "i2s_input.h"
#include "uart_control.h"
#include "usb_audio.h"

#include "i2s_input_pi.h"
#include "z4.h"

// ---------------------------------------------------------------------------------------------------
// The external-clock I2S input. DSPi's lock says the master's rate is known. Here the outputs then follow
// that master through PLLA (i2s_input_pi.c), so the drain, the prefill's end and the delivery also wait
// for the follower. The rate check comes first, since the follower can only lock at the master's rate.

static uint32_t i2s_prefill_drains, i2s_prefill_starts;

static bool i2s_follower_ready(void) {
    return active_input_source != INPUT_SOURCE_I2S || i2s_clock_mode != I2S_CLOCK_MODE_SLAVE ||
           i2s_input_pi_follower_locked();
}

static bool prefill_done(uint8_t slot) {
    if (!slot_fill_at_target(slot) || !i2s_follower_ready()) {
        return false;
    }
    i2s_prefill_starts += active_input_source == INPUT_SOURCE_I2S;
    return true;
}

static void prefill_begin(void) {
    i2s_input_discard_queued();
    i2s_prefill_drains++;
}

void z4_i2s_prefill_counts(uint32_t *drains, uint32_t *starts) {
    *drains = i2s_prefill_drains;
    *starts = i2s_prefill_starts;
}

// ---------------------------------------------------------------------------------------------------
// The calls main.c makes that the port answers

#define main dspi_main

// The head of each pass, and the one call between core0_init() and the loop.
#define watchdog_enable(delay_ms, pause) z4_loop_begin()
#define watchdog_update() z4_loop_pass()

// TinyUSB hands over received audio only inside tud_task(), so every delivery runs it, the settle loops'
// included. lock_gated is pipeline_service_producer()'s argument: true at the main loop's own delivery
// points, the only places where a starting stream may restart the pipeline.
#define input_delivery_mark() (z4_delivery_begin(lock_gated), (input_delivery_mark)())
#define output_rings_idle_pump() ((output_rings_idle_pump)(), z4_delivery_end())
#define tud_task() z4_tud_task()

// The UART and I2C control interfaces and the control surfaces' pins are not driven on the Pi: their
// settings are checked, stored and read back, but nothing polls them.
#define uart_ctrl_poll() ((void)0)
#define i2c_ctrl_poll() ((void)0)
#define control_surfaces_tick() ((void)0)

#define slot_fill_at_target(slot) prefill_done(slot)
#define i2s_input_discard_queued() prefill_begin()
#define i2s_slave_check_rate_change() ((i2s_slave_check_rate_change)() || !i2s_follower_ready())
#define i2s_input_poll() \
    do { \
        if (!lock_gated || i2s_follower_ready()) \
            (i2s_input_poll)(); \
    } while (0)

// GPIO 23 and 25 are a Pico's regulator mode and LED. On the Pi they are I2S input pins, so main.c must
// not drive them. They are its only pins set up this way; it releases others with GPIO_IN.
#define gpio_init(pin) ((void)0)
#define gpio_put(pin, value) ((void)0)
#define gpio_set_dir(pin, out) ((out) ? (void)0 : (gpio_set_dir)(pin, out))

#include "main.c"

#undef main

// ---------------------------------------------------------------------------------------------------
// What main_z4.c needs of main.c's private functions

void z4_dspi_run(void) {
    dspi_main();
}

// A host stream is starting: its rate, then a synchronized restart.
void z4_stream_restart(void) {
    uint32_t rate = z4_host_rate();
    if (audio_state.freq != rate) {
        perform_rate_change(rate, false);
        dsp_update_delay_samples((float)rate);
    } else {
        prepare_pipeline_reset(PRESET_MUTE_SAMPLES);
        complete_pipeline_reset();
    }
    pipeline_reset_cpu_metering();
}
