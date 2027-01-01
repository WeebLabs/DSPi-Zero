// The RP2350's UART, as DSPi's control interface uses it (uart_control.c), on the Pi's UART0 at GPIO 14 and 15.
// Both are ARM PL011s with the same registers, so DSPi reads and writes the Pi's directly (hardware/uart.h).
//
// The boot log has the same UART and pins. It stops while the interface is up, and starts again after.

#include "uart.h"
#include "board.h"

#include "hardware/uart.h"      // after the Pi's uart.h: it renames the SDK's uart_init
#include "z4/uart_ctrl_pi.h"

#define REG(off)    (*(volatile uint32_t *)(0x3F201000u + (off)))
#define UART_DR     REG(0x00)
#define UART_FR     REG(0x18)
#define UART_IBRD   REG(0x24)
#define UART_FBRD   REG(0x28)
#define UART_LCRH   REG(0x2C)
#define UART_CR     REG(0x30)
#define UART_IFLS   REG(0x34)
#define UART_IMSC   REG(0x38)
#define UART_ICR    REG(0x44)
#define FR_BUSY     (1u << 3)
#define FR_RXFE     (1u << 4)
#define FR_TXFF     (1u << 5)
#define LCRH_FEN    (1u << 4)
#define CR_ON       (1u | 1u << 8 | 1u << 9)        // UARTEN, TXE, RXE
#define CR_LOOP     (1u << 7)                       // TXD feeds RXD inside the block
#define INT_RX      (1u << 4 | 1u << 6)             // the FIFO at its level, and bytes left waiting in it
#define DR_ERRORS   0xF00u

uart_hw_t pico_shim_uart1_hw;       // uart1, which no header pin has

static uint32_t baud_now;

uint uart_set_baudrate(uart_inst_t *uart, uint baudrate) {
    if (uart != uart0 || !baudrate) {
        return baudrate;
    }
    uint32_t div = (BOARD_UART_CLOCK_HZ * 4u + baudrate / 2u) / baudrate;
    UART_IBRD = div >> 6;
    UART_FBRD = div & 0x3Fu;
    UART_LCRH = UART_LCRH;          // takes the divider up
    baud_now = (BOARD_UART_CLOCK_HZ * 4u + div / 2u) / div;
    return baud_now;
}

uint uart_init(uart_inst_t *uart, uint baudrate) {
    if (uart != uart0) {
        return baudrate;
    }
    uart_log_off();
    UART_IMSC = 0;
    UART_LCRH &= ~LCRH_FEN;         // drops what the log still had in the FIFO
    for (uint32_t t0 = board_micros(); (UART_FR & FR_BUSY) && board_micros() - t0 < 100u;) {}
    UART_CR = 0;
    UART_ICR = 0x7FFu;
    uart_set_baudrate(uart, baudrate);
    uart_set_format(uart, 8, 1, UART_PARITY_NONE);
    uart_set_fifo_enabled(uart, true);
    UART_IFLS = 0;                  // 2 of 16 bytes: 140 us in hand at 1 Mbaud
    UART_CR = CR_ON;
    return baud_now;
}

void uart_deinit(uart_inst_t *uart) {
    if (uart == uart0) {
        uart_bench_end();
        UART_IMSC = 0;
        UART_LCRH &= ~LCRH_FEN;     // what is left unsent is dropped, rather than waited for
        uart_log_on();
    }
}

void uart_set_format(uart_inst_t *uart, uint data_bits, uint stop_bits, uart_parity_t parity) {
    if (uart == uart0) {
        UART_LCRH = (UART_LCRH & LCRH_FEN) | (data_bits - 5u) << 5 | (stop_bits == 2u) << 3 |
                    (parity != UART_PARITY_NONE) << 1 | (parity == UART_PARITY_EVEN) << 2;
    }
}
void uart_set_hw_flow(uart_inst_t *uart, bool cts, bool rts) {
    (void)uart, (void)cts, (void)rts;       // DSPi asks for none, as uart_init() left it
}
void uart_set_fifo_enabled(uart_inst_t *uart, bool enabled) {
    if (uart == uart0) {
        UART_LCRH = enabled ? UART_LCRH | LCRH_FEN : UART_LCRH & ~LCRH_FEN;
    }
}
void uart_set_irq_enables(uart_inst_t *uart, bool rx_has_data, bool tx_needs_data) {
    (void)tx_needs_data;                    // DSPi fills the FIFO from its main loop
    if (uart == uart0) {
        UART_IMSC = rx_has_data ? INT_RX : 0;
    }
}
bool uart_is_writable(uart_inst_t *uart) {
    return uart != uart0 || !(UART_FR & FR_TXFF);
}

// ---------------------------------------------------------------------------------------------------
// The loop-back test. The request's bytes go out through the UART and come back in, to DSPi's own receive
// interrupt. From then on, what comes back is DSPi's reply, and is kept here instead. With another DSPi wired to
// the pins, the request goes to that one, and all that comes in is its reply.

uint8_t uart_bench_out[UART_BENCH_SEND_MAX];
uint8_t uart_bench_in[UART_BENCH_TAKE_MAX];
static volatile uint32_t for_dspi, taken;
static uint32_t to_send, sent, errors, reads;
static volatile bool testing;

bool uart_is_readable(uart_inst_t *uart) {
    if (uart != uart0 || (UART_FR & FR_RXFE)) {
        return false;
    }
    if (!testing) {
        return true;
    }
    if (for_dspi) {
        for_dspi--;
        return true;
    }
    reads++;
    while (!(UART_FR & FR_RXFE)) {
        uint32_t d = UART_DR;
        errors += (d & DR_ERRORS) != 0;
        if (taken < UART_BENCH_TAKE_MAX) {
            uart_bench_in[taken++] = (uint8_t)d;
        }
    }
    return false;
}

void uart_bench_send(uint32_t n, bool wired) {
    UART_CR = wired ? CR_ON : CR_ON | CR_LOOP;
    to_send = n < UART_BENCH_SEND_MAX ? n : UART_BENCH_SEND_MAX;
    sent = taken = 0;
    for_dspi = wired ? 0 : to_send;
    testing = true;
}

void uart_bench_end(void) {
    if (testing) {
        UART_CR = CR_ON;
        testing = false;
        to_send = sent = for_dspi = 0;
    }
}

void uart_bench_status(uart_bench_status_t *out) {
    *out = (uart_bench_status_t){taken, to_send - sent, errors, baud_now, reads};
}

void uart_ctrl_pi_poll(void) {
    while (sent < to_send && !(UART_FR & FR_TXFF)) {
        UART_DR = uart_bench_out[sent++];
    }
}
