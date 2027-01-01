#pragma once

#include <stdbool.h>
#include <stdint.h>

// The UART under DSPi's control interface, looped back onto itself so that it can be tested without wiring:
// see uart_ctrl_pi.c.
#define UART_BENCH_SEND_MAX 6144u
#define UART_BENCH_TAKE_MAX 8192u

typedef struct {
    uint32_t taken;         // bytes the UART sent since the last request went out
    uint32_t unsent;        // of the request
    uint32_t errors;        // bytes received with a framing, parity or overrun error, since power-up
    uint32_t baud, irqs;
} uart_bench_status_t;

extern uint8_t uart_bench_out[UART_BENCH_SEND_MAX];     // the request
extern uint8_t uart_bench_in[UART_BENCH_TAKE_MAX];      // what was sent back

void uart_bench_send(uint32_t n, bool wired);   // n = 0 only listens; wired asks a DSPi on the pins instead
void uart_bench_end(void);
void uart_bench_status(uart_bench_status_t *out);
void uart_ctrl_pi_poll(void);       // every pass of the main loop
