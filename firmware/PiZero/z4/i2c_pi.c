// The RP2350's I2C master, as DSPi's display code uses it, on the Pi's BSC1 (GPIO 2 and 3).
//
// DSPi writes words to data_cmd (a byte, with bit 9 for a STOP after it) whenever the FIFO has room, and the
// block sends them on its own. The BSC wants a transfer's length before it starts, so the words wait in a
// queue until their STOP is there, and i2c_pi_poll() runs one transfer at a time, a few register accesses
// each pass. data_cmd is plain memory: a word DSPi has stored is taken when it next asks for room, or here.

#include "hardware/gpio.h"
#include "hardware/i2c.h"
#include "pico/i2c_slave.h"

#include "broadcom/gen/vcmailbox.h"
#include "mbox.h"
#include "z4/i2c_pi.h"

#define BSC_REG(off) (*(volatile uint32_t *)(0x3F804000u + (off)))
#define BSC_C 0x00u
#define BSC_S 0x04u
#define BSC_DLEN 0x08u
#define BSC_A 0x0Cu
#define BSC_FIFO 0x10u
#define BSC_DIV 0x14u
#define C_ENABLE 0x8000u
#define C_START 0x80u
#define C_CLEAR 0x30u
#define S_CLKT 0x200u
#define S_ERR 0x100u        // the address or a byte was not acknowledged
#define S_TXD 0x10u         // the FIFO has room
#define S_DONE 0x02u
#define S_TA 0x01u          // still on the bus: an error shows before the STOP is out

#define WORD_STOP 0x200u
#define NO_WORD 0xFFFFFFFFu
#define QUEUE 512u          // a power of two, and more than DSPi's longest transfer (a 128-pixel row)

i2c_hw_t pico_shim_i2c_hw[2];
#define I2C1_HW (&pico_shim_i2c_hw[1])

static uint16_t queue[QUEUE];
static uint32_t head, queued;
static uint32_t sending;    // bytes of the running transfer not yet in the FIFO
static bool up, running;
static i2c_pi_status_t st;

static void reset_bus(void) {
    BSC_REG(BSC_C) = C_CLEAR;
    BSC_REG(BSC_S) = S_CLKT | S_ERR | S_DONE;
    queued = sending = 0;
    running = false;
    I2C1_HW->data_cmd = NO_WORD;
}

// Takes the word DSPi has stored, if any. After an abort everything is dropped until the next i2c_init(), as
// the RP2350's block does until the abort is cleared.
static void take_word(void) {
    uint32_t w = I2C1_HW->data_cmd;
    if (w == NO_WORD) {
        return;
    }
    I2C1_HW->data_cmd = NO_WORD;
    if (!st.aborted && queued < QUEUE) {
        queue[(head + queued++) % QUEUE] = (uint16_t)w;
    }
}

uint i2c_init(i2c_inst_t *i2c, uint baudrate) {
    if (i2c != i2c1) {
        return baudrate;
    }
    static uint32_t core_hz;
    if (!core_hz) {
        core_hz = mbox_clock_rate(VCMAILBOX_CLOCK_CORE);
        core_hz = core_hz ? core_hz : 400000000u;
    }
    reset_bus();
    BSC_REG(BSC_DIV) = (core_hz / baudrate + 1u) & ~1u;
    st.core_hz = core_hz;
    st.baud = baudrate;
    st.aborted = 0;
    I2C1_HW->tx_abrt_source = 0;
    up = true;
    return baudrate;
}

void i2c_deinit(i2c_inst_t *i2c) {
    if (i2c == i2c1 && up) {
        reset_bus();
        up = false;
    }
}

size_t i2c_get_write_available(i2c_inst_t *i2c) {
    if (i2c != i2c1 || !up) {
        return 0;
    }
    take_word();
    return QUEUE - queued;
}

static void fill_fifo(void) {
    while (sending && BSC_REG(BSC_S) & S_TXD) {
        BSC_REG(BSC_FIFO) = queue[head] & 0xFFu;
        head = (head + 1u) % QUEUE;
        queued--;
        sending--;
    }
}

void i2c_pi_poll(void) {
    if (!up) {
        return;
    }
    take_word();
    if (running) {
        uint32_t s = BSC_REG(BSC_S);
        if (s & S_TA) {
            fill_fifo();    // stopped now, the block would fail the next transfer too, and not say so
        } else if (s & (S_ERR | S_CLKT) || (s & S_DONE && sending)) {
            reset_bus();
            st.aborted = 1;
            st.aborts++;
            I2C1_HW->tx_abrt_source = 1;
        } else if (s & S_DONE) {
            BSC_REG(BSC_S) = S_DONE;
            running = false;
            st.transfers++;
        } else {
            fill_fifo();
        }
        return;
    }
    uint32_t n = 0;
    while (n < queued && !(queue[(head + n) % QUEUE] & WORD_STOP)) {
        n++;
    }
    if (n == queued) {
        return;             // no whole transfer yet
    }
    sending = n + 1u;
    st.bytes += sending;
    BSC_REG(BSC_A) = I2C1_HW->tar & 0x7Fu;
    BSC_REG(BSC_DLEN) = sending;
    BSC_REG(BSC_S) = S_CLKT | S_ERR | S_DONE;
    BSC_REG(BSC_C) = C_ENABLE | C_CLEAR;
    BSC_REG(BSC_C) = C_ENABLE | C_START;
    running = true;
    fill_fifo();
}

void i2c_pi_status(i2c_pi_status_t *out) {
    *out = st;
}

// ---------------------------------------------------------------------------------------------------
// The I2C control interface is a target, which the BSC is not

size_t i2c_get_read_available(i2c_inst_t *i2c) {
    (void)i2c;
    return 0;
}
uint8_t i2c_read_byte_raw(i2c_inst_t *i2c) {
    (void)i2c;
    return 0;
}
void i2c_write_byte_raw(i2c_inst_t *i2c, uint8_t value) {
    (void)i2c, (void)value;
}
void i2c_slave_init(i2c_inst_t *i2c, uint8_t address, i2c_slave_handler_t handler) {
    (void)i2c, (void)address, (void)handler;
}
void i2c_slave_deinit(i2c_inst_t *i2c) {
    (void)i2c;
}
