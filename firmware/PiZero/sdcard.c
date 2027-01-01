#include "sdcard.h"

#include <string.h>

#include "board.h"
#include "mbox.h"

#include "broadcom/defines.h"
#include "broadcom/gpio.h"
#include "broadcom/gen/vcmailbox.h"

#define SD_BASE   (SYSTMR_BASE - 0x3000u + 0x300000u)
#define REG(off)    (*(volatile uint32_t *)(SD_BASE + (off)))
#define REG_GPIO(off) (*(volatile uint32_t *)(SYSTMR_BASE - 0x3000u + 0x200000u + (off)))
#define R_BLKSIZECNT 0x04u
#define R_ARG1      0x08u
#define R_CMDTM     0x0Cu
#define R_RESP0     0x10u
#define R_DATA      0x20u
#define R_STATUS    0x24u
#define R_CONTROL0  0x28u
#define R_CONTROL1  0x2Cu
#define R_INTERRUPT 0x30u
#define R_IRPT_MASK 0x34u
#define R_IRPT_EN   0x38u
#define R_CONTROL2  0x3Cu

#define ST_CMD_INHIBIT  (1u << 0)
#define ST_DAT_INHIBIT  (1u << 1)
#define ST_DAT0         (1u << 20)      // low while the card is busy programming
#define C0_4BIT         (1u << 1)
#define C0_POWER_3V3    (0xFu << 8)     // plain SDHCI's bus power; the Pi's block has no such switch
#define C1_CLK_INTLEN   (1u << 0)
#define C1_CLK_STABLE   (1u << 1)
#define C1_CLK_EN       (1u << 2)
#define C1_TOUNIT_MAX   (0xEu << 16)
#define C1_SRST_HC      (1u << 24)
#define C1_SRST_CMD     (1u << 25)
#define C1_SRST_DATA    (1u << 26)
#define INT_CMD_DONE    (1u << 0)
#define INT_DATA_DONE   (1u << 1)
#define INT_WRITE_RDY   (1u << 4)
#define INT_READ_RDY    (1u << 5)
#define INT_ERR         (1u << 15)
#define INT_ERRORS      0xFFFF8000u

#define CM_BLKCNT_EN    (1u << 1)
#define CM_AUTO_CMD12   (1u << 2)
#define CM_READ         (1u << 4)
#define CM_MULTI        (1u << 5)
#define CM_RSP136       (1u << 16)
#define CM_RSP48        (2u << 16)
#define CM_RSP48B       (3u << 16)
#define CM_CRCCHK       (1u << 19)
#define CM_IXCHK        (1u << 20)
#define CM_ISDATA       (1u << 21)
#define CM_ABORT        (3u << 22)
#define CMD(n)          ((uint32_t)(n) << 24)
#define R1              (CM_RSP48 | CM_CRCCHK | CM_IXCHK)

#define R1_ERRORS       0xFDF98008u     // a card status with any error bit set
#define R1_STATE(s)     ((s) >> 9 & 0xFu)
#define STATE_TRAN      4u
#define STATE_DATA      5u
#define STATE_RCV       6u
#define R1_READY        (1u << 8)

#define CMD_TIMEOUT_US  100000u
#define READ_TIMEOUT_US 250000u
#define BUSY_TIMEOUT_US 1000000u        // the standard allows 250 to 500 ms for a write

static sd_status_t st;
static uint32_t rca;
static bool block_addressed;    // SDHC and SDXC count in blocks, older cards in bytes
static uint32_t write_gap_us = 6;

static bool fail(uint32_t error, uint32_t status) {
    st.error = error;
    st.status = status;
    return false;
}

// The block loses a register write that follows another within two card clocks, the data port excepted.
static void put(uint32_t off, uint32_t v) {
    REG(off) = v;
    board_delay_us(write_gap_us);
}

static bool wait_clear(uint32_t off, uint32_t bits, uint32_t timeout_us) {
    uint32_t t0 = board_micros();
    while (REG(off) & bits) {
        if (board_micros() - t0 > timeout_us) {
            return false;
        }
    }
    return true;
}

// Waits for `want` in the interrupt word and clears it. Returns the word, with INT_ERR set after a timeout.
static uint32_t wait_int(uint32_t want, uint32_t timeout_us) {
    uint32_t t0 = board_micros(), v;
    while (!((v = REG(R_INTERRUPT)) & (want | INT_ERRORS))) {
        if (board_micros() - t0 > timeout_us) {
            return INT_ERR;
        }
    }
    put(R_INTERRUPT, v & (want | INT_ERRORS));
    return v;
}

static void reset_lines(void) {
    put(R_CONTROL1, REG(R_CONTROL1) | C1_SRST_CMD | C1_SRST_DATA);
    wait_clear(R_CONTROL1, C1_SRST_CMD | C1_SRST_DATA, 10000u);
    put(R_INTERRUPT, 0xFFFFFFFFu);
}

static bool command(uint32_t cmdtm, uint32_t arg, uint32_t *resp) {
    if (!wait_clear(R_STATUS, ST_CMD_INHIBIT | ((cmdtm & CM_ISDATA) ? ST_DAT_INHIBIT : 0), CMD_TIMEOUT_US)) {
        reset_lines();
        return false;
    }
    put(R_INTERRUPT, REG(R_INTERRUPT));
    put(R_ARG1, arg);
    put(R_CMDTM, cmdtm);
    uint32_t v = wait_int(INT_CMD_DONE, CMD_TIMEOUT_US);
    if (v & INT_ERRORS) {
        st.status = v;
        reset_lines();
        return false;
    }
    if (resp) {
        for (uint32_t i = 0; i < ((cmdtm & CM_RSP48B) == CM_RSP136 ? 4u : 1u); i++) {
            resp[i] = REG(R_RESP0 + 4u * i);
        }
    }
    if ((cmdtm & CM_RSP48B) == CM_RSP48B && !(cmdtm & CM_ISDATA)) {
        v = wait_int(INT_DATA_DONE, BUSY_TIMEOUT_US);   // the end of the busy the card signals
        if (v & INT_ERRORS) {
            st.status = v;
            reset_lines();
            return false;
        }
    }
    return true;
}

static bool app_command(uint32_t cmdtm, uint32_t arg, uint32_t *resp) {
    uint32_t r;
    return command(CMD(55) | R1, rca, &r) && command(cmdtm, arg, resp);
}

static bool set_clock(uint32_t base_hz, uint32_t hz) {
    uint32_t div = (base_hz + 2u * hz - 1u) / (2u * hz);    // SDHCI 3: the base over twice this, never above hz
    if (div > 0x3FFu) {
        div = 0x3FFu;
    }
    if (div == 0) {
        div = 1;
    }
    put(R_CONTROL1, REG(R_CONTROL1) & ~C1_CLK_EN);
    uint32_t c1 = (REG(R_CONTROL1) & ~0xFFE0u) | (div & 0xFFu) << 8 | (div >> 8) << 6 | C1_TOUNIT_MAX | C1_CLK_INTLEN;
    put(R_CONTROL1, c1);
    uint32_t t0 = board_micros();
    while (!(REG(R_CONTROL1) & C1_CLK_STABLE)) {
        if (board_micros() - t0 > 100000u) {
            return false;
        }
    }
    put(R_CONTROL1, c1 | C1_CLK_EN);
    st.clock_hz = base_hz / (2u * div);
    write_gap_us = 2000000u / st.clock_hz + 1u;
    board_delay_us(200);
    return true;
}

static uint32_t csd_blocks(const uint32_t *r) {
    // The controller drops the CSD's last byte, so bit n of the register is bit n - 8 here.
    if (((r[3] >> 22) & 3u) == 1u) {        // version 2: C_SIZE is CSD bits 69 to 48
        return (((r[1] >> 8) & 0x3FFFFFu) + 1u) * 1024u;
    }
    uint32_t c_size = (r[2] & 0x3u) << 10 | r[1] >> 22, mult = (r[1] >> 7) & 7u, len = (r[2] >> 8) & 0xFu;
    return ((c_size + 1u) << (mult + 2u)) << (len - 9u);
}

// The BCM2837's pull sequence for GPIO 32 to 53: control, wait, clock to the pins, wait, both cleared.
static void pull(uint32_t pud, uint32_t pins) {
    REG_GPIO(0x94u) = pud;
    board_delay_us(2);
    REG_GPIO(0x9Cu) = pins;
    board_delay_us(2);
    REG_GPIO(0x94u) = 0;
    REG_GPIO(0x9Cu) = 0;
}

static bool card_init(void) {
        mbox_set_power_state(VCMAILBOX_DEVICE_SD_CARD, 1);
    uint32_t base = mbox_clock_rate(VCMAILBOX_CLOCK_EMMC);
    if (base < 1000000u) {
        base = mbox_set_clock_rate(VCMAILBOX_CLOCK_EMMC, 200000000u);
    }
    if (base < 1000000u) {
        return fail(SD_ERR_CONTROLLER, base);
    }
    // The card's pins, on the firmware's controller at ALT0 until now. Pull-ups on all but the clock.
    for (uint8_t pin = 48; pin <= 53; pin++) {
        gpio_set_function(pin, GPIO_FUNCTION_ALT3);
    }
    pull(0u, 1u << (48 - 32));
    pull(2u, 0x1Fu << (49 - 32));
    write_gap_us = 6;
    put(R_CONTROL1, C1_SRST_HC);
    if (!wait_clear(R_CONTROL1, C1_SRST_HC, 100000u)) {
        return fail(SD_ERR_CONTROLLER, REG(R_CONTROL1));
    }
    put(R_CONTROL0, C0_POWER_3V3);
    put(R_CONTROL2, 0);
    put(R_IRPT_EN, 0);                      // polled: nothing reaches the interrupt controller
    put(R_IRPT_MASK, 0xFFFFFFFFu);
    if (!set_clock(base, 400000u)) {
        return fail(SD_ERR_CONTROLLER, REG(R_CONTROL1));
    }
    board_delay_us(2000);
    put(R_INTERRUPT, 0xFFFFFFFFu);

    uint32_t r[4];
    rca = 0;
    command(CMD(0), 0, NULL);
    board_delay_us(1000);
    bool v2 = command(CMD(8) | R1, 0x1AAu, r) && (r[0] & 0xFFFu) == 0x1AAu;
    uint32_t t0 = board_micros();
    do {
        if (!app_command(CMD(41) | CM_RSP48, 0x00FF8000u | (v2 ? 1u << 30 : 0), r)) {
            return fail(SD_ERR_NO_CARD, st.status);
        }
        if (board_micros() - t0 > 1500000u) {
            return fail(SD_ERR_INIT, r[0]);
        }
    } while (!(r[0] & 0x80000000u));
    block_addressed = (r[0] >> 30) & 1u;
    if (!command(CMD(2) | CM_RSP136 | CM_CRCCHK, 0, r) || !command(CMD(3) | R1, 0, r)) {
        return fail(SD_ERR_INIT, 3);
    }
    rca = r[0] & 0xFFFF0000u;
    if (!command(CMD(9) | CM_RSP136 | CM_CRCCHK, rca, r)) {
        return fail(SD_ERR_INIT, 9);
    }
    st.blocks = csd_blocks(r);
    if (!command(CMD(7) | CM_RSP48B | CM_CRCCHK | CM_IXCHK, rca, r) || !command(CMD(16) | R1, 512, r) ||
        !app_command(CMD(6) | R1, 2, r)) {
        return fail(SD_ERR_INIT, 7);
    }
    put(R_CONTROL0, REG(R_CONTROL0) | C0_4BIT);
    if (!set_clock(base, 25000000u)) {
        return fail(SD_ERR_CONTROLLER, REG(R_CONTROL1));
    }
    return true;
}

bool sd_init(void) {
    uint32_t t0 = board_micros();
    memset(&st, 0, sizeof(st));
    st.ready = card_init();
    st.init_us = board_micros() - t0;
    return st.ready;
}

// The card is out of any transfer and reports no error. A write's errors show here.
static bool card_settled(void) {
    uint32_t t0 = board_micros(), r = 0;
    do {
        if (!command(CMD(13) | R1, rca, &r)) {
            return false;
        }
        if (r & R1_ERRORS) {
            st.status = r;
            return false;
        }
        if (R1_STATE(r) == STATE_TRAN && (r & R1_READY)) {
            return true;
        }
    } while (board_micros() - t0 < BUSY_TIMEOUT_US);
    st.status = r;
    return false;
}

static bool transfer(uint32_t lba, uint32_t *buf, uint32_t blocks, bool read) {
    uint32_t r, v;
    put(R_BLKSIZECNT, blocks << 16 | 512u);
    uint32_t cm = CM_ISDATA | R1 | CM_BLKCNT_EN | (read ? CM_READ : 0);
    cm |= blocks > 1u ? CM_MULTI | CM_AUTO_CMD12 | CMD(read ? 18 : 25) : CMD(read ? 17 : 24);
    if (!command(cm, block_addressed ? lba : lba * 512u, &r)) {
        return false;
    }
    if (r & R1_ERRORS) {
        st.status = r;
        return false;
    }
    for (uint32_t b = 0; b < blocks; b++) {
        v = wait_int(read ? INT_READ_RDY : INT_WRITE_RDY, read ? READ_TIMEOUT_US : BUSY_TIMEOUT_US);
        if (v & INT_ERRORS) {
            st.status = v;
            return false;
        }
        for (uint32_t i = 0; i < 128u; i++) {
            if (read) {
                *buf++ = REG(R_DATA);
            } else {
                REG(R_DATA) = *buf++;
            }
        }
    }
    v = wait_int(INT_DATA_DONE, BUSY_TIMEOUT_US);
    if (v & INT_ERRORS) {
        st.status = v;
        return false;
    }
    return card_settled();
}

static bool transfer_all(uint32_t lba, uint8_t *buf, uint32_t blocks, bool read) {
    if (!st.ready || (uintptr_t)buf & 3u || blocks > st.blocks || lba > st.blocks - blocks) {
        return fail(SD_ERR_RANGE, lba);
    }
    while (blocks) {
        uint32_t n = blocks < 128u ? blocks : 128u;
        uint32_t tries = 0;
        while (!transfer(lba, (uint32_t *)(void *)buf, n, read)) {
            uint32_t why = st.status, r;
            reset_lines();
            command(CMD(12) | CM_ABORT | CM_RSP48B | CM_CRCCHK | CM_IXCHK, 0, &r);     // out of any transfer left open
            reset_lines();
            if (!card_settled()) {
                card_settled();     // the first reply after an error carries and clears it
            }
            if (++tries == 3u) {
                return fail(read ? SD_ERR_READ : SD_ERR_WRITE, why);
            }
            st.retries++;
        }
        lba += n;
        buf += n * 512u;
        blocks -= n;
    }
    return true;
}

bool sd_read(uint32_t lba, void *buf, uint32_t blocks) {
    return transfer_all(lba, buf, blocks, true);
}

bool sd_write(uint32_t lba, const void *buf, uint32_t blocks) {
    uint32_t t0 = board_micros();
    bool ok = transfer_all(lba, (uint8_t *)(uintptr_t)buf, blocks, false);
    uint32_t us = board_micros() - t0;
    st.write_max_us = us > st.write_max_us ? us : st.write_max_us;
    return ok;
}

// ---------------------------------------------------------------------------------------------------
// Writing in the background

static struct {
    enum { W_IDLE, W_COMMAND, W_DATA, W_PROGRAM, W_CHECK, W_RECOVER } state;
    uint32_t lba, blocks, stride, sent, tries, since_us, why;
    const uint8_t *buf;
} w;

static void w_enter(uint32_t state) {
    w.state = state;
    w.since_us = board_micros();
}

static sd_progress_t w_failed(uint32_t why) {
    if (w.state != W_RECOVER) {
        w.why = why;
        reset_lines();
        w_enter(W_RECOVER);
        return SD_BUSY;
    }
    if (++w.tries < 3u) {
        st.retries++;
        w_enter(W_COMMAND);
        return SD_BUSY;
    }
    w.state = W_IDLE;
    fail(SD_ERR_WRITE, w.why);
    return SD_FAILED;
}

bool sd_write_begin(uint32_t lba, const void *buf, uint32_t blocks, uint32_t stride) {
    if (!st.ready || ((uintptr_t)buf | stride) & 3u || blocks - 1u >= 128u || lba > st.blocks - blocks) {
        return fail(SD_ERR_RANGE, lba);
    }
    w.lba = lba;
    w.buf = buf;
    w.blocks = blocks;
    w.stride = stride;
    w.tries = 0;
    w_enter(W_COMMAND);
    return true;
}

sd_progress_t sd_write_poll(void) {
    uint32_t v, r = 0;
    bool late = board_micros() - w.since_us > BUSY_TIMEOUT_US;
    switch (w.state) {
    case W_COMMAND:
        w.sent = 0;
        put(R_BLKSIZECNT, w.blocks << 16 | 512u);
        if (!command((w.blocks > 1u ? CMD(25) | CM_MULTI | CM_AUTO_CMD12 : CMD(24)) | CM_ISDATA | R1 | CM_BLKCNT_EN,
                     block_addressed ? w.lba : w.lba * 512u, &r)) {
            return w_failed(st.status);
        }
        if (r & R1_ERRORS) {
            return w_failed(r);
        }
        w_enter(W_DATA);
        return SD_BUSY;
    case W_DATA:
    case W_PROGRAM:
        v = REG(R_INTERRUPT);
        if (v & INT_ERRORS) {
            return w_failed(v);
        }
        if (!(v & (w.state == W_DATA ? INT_WRITE_RDY : INT_DATA_DONE))) {
            return late ? w_failed(INT_ERR) : SD_BUSY;
        }
        if (w.state == W_DATA) {
            put(R_INTERRUPT, INT_WRITE_RDY);
            const uint32_t *from = (const uint32_t *)(const void *)(w.buf + w.sent * w.stride);
            for (uint32_t i = 0; i < 128u; i++) {
                REG(R_DATA) = from[i];
            }
            w_enter(++w.sent < w.blocks ? W_DATA : W_PROGRAM);
        } else {
            put(R_INTERRUPT, INT_DATA_DONE);
            w_enter(W_CHECK);
        }
        return SD_BUSY;
    case W_CHECK:       // the card's own word that the block is written
        if (!command(CMD(13) | R1, rca, &r)) {
            return w_failed(st.status);
        }
        if (r & R1_ERRORS) {
            return w_failed(r);
        }
        if (R1_STATE(r) == STATE_TRAN && (r & R1_READY)) {
            w.state = W_IDLE;
            return SD_DONE;
        }
        return late ? w_failed(r) : SD_BUSY;
    case W_RECOVER:     // until the card is out of the transfer that failed. Its reply clears the error
        if (command(CMD(13) | R1, rca, &r)) {
            if (R1_STATE(r) == STATE_TRAN && !(r & R1_ERRORS)) {
                return w_failed(0);
            }
            if (R1_STATE(r) == STATE_DATA || R1_STATE(r) == STATE_RCV) {
                command(CMD(12) | CM_ABORT | R1, 0, &r);
            }
        }
        return late ? w_failed(0) : SD_BUSY;
    default:
        return SD_FAILED;
    }
}

void sd_status(sd_status_t *out) {
    *out = st;
}
