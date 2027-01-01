#pragma once

#include <stdint.h>

// DSPi's I2C master on the Pi's BSC1: see i2c_pi.c.
typedef struct {
    uint32_t transfers, bytes;      // finished transfers, and the bytes put into transfers
    uint32_t aborts;                // no acknowledge, or the clock held low too long
    uint32_t aborted;               // 1 from an abort to DSPi's next attempt
    uint32_t core_hz, baud;
} i2c_pi_status_t;

void i2c_pi_poll(void);     // every pass of the main loop
void i2c_pi_status(i2c_pi_status_t *out);
