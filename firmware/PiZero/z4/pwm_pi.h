#pragma once

#include <stdbool.h>
#include <stdint.h>

// PWM on any header GPIO, for DSPi's dimmed LEDs and outputs: see pwm_pi.c.
typedef struct {
    uint32_t periods, edges;    // since power-up; both stand still while no pin is part-way
    uint32_t late_ns;           // the latest edge since the last pwm_pi_status()
    uint32_t block_pins;        // the pins on the PWM block
    uint32_t cycles;            // CPU cycles in the edges' interrupt, wrapping
} pwm_pi_status_t;

uint32_t pwm_pi_claim(uint32_t gpio);   // starts the pin, and returns the GPFSEL value it needs
uint32_t pwm_pi_lend_block(bool lend);   // the block to an output slot: the pins to make plain outputs, now on the timer
bool pwm_pi_release(uint32_t gpio);     // false if it was not claimed; the caller makes it an input
void pwm_pi_wrap(uint32_t wrap);        // the level that is fully on, for every pin
void pwm_pi_level(uint32_t gpio, uint32_t level);
void pwm_pi_poll(void);                 // every pass of the main loop: puts new levels into effect
void pwm_pi_status(pwm_pi_status_t *out);
