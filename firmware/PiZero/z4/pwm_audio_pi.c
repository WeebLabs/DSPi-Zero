// The Pi's PWM block as an output slot. Both its channels take their pulse widths from one FIFO, which a DMA
// channel keeps full from a ring, so a running stream costs the CPU nothing beyond filling the ring.
//
// The block runs from the SMI's clock source at a fixed fraction of the SMI's clock (smi_out_pwm_clock()), so
// the two never drift apart, whatever trims or moves the PLL. A stream starts at a known SMI frame and then
// stays with it, which lets the SMI's composer fill this ring too, frame for frame.

#include "pwm_audio_pi.h"

#include "board.h"
#include "irq.h"
#include "mbox.h"
#include "pwm_audio_mod.h"
#include "smi_out.h"

#define REG(a)      (*(volatile uint32_t *)(a))
#define PWM_CTL     REG(0x3F20C000u)
#define PWM_STA     REG(0x3F20C004u)
#define PWM_DMAC    REG(0x3F20C008u)
#define PWM_RNG(ch) REG(0x3F20C010u + 0x10u * (ch))
#define PWM_DAT(ch) REG(0x3F20C014u + 0x10u * (ch))
#define PWM_FIFO_BUS 0x7E20C018u
#define CTL_BOTH(v) ((v) | (v) << 8)
#define CTL_HOLD    CTL_BOTH(0x81u)             // PWEN, and MSEN for one pulse a period
#define CTL_STREAM  CTL_BOTH(0xA1u)             // and USEF: widths from the FIFO
#define CTL_CLRF    (1u << 6)
#define STA_FULL    1u
// The gap flags (0x30) among these come and go from start to start, with no pulse lost: the pins stay in step.
#define STA_ERRORS  0x1FCu
#define DMAC_ON     (1u << 31 | 4u << 8 | 8u)   // refill below 8 of the 16 words, urgently below 4

#define DMA_BASE(ch)    (0x3F007000u + 0x100u * (ch))
#define DMA_CS(ch)      REG(DMA_BASE(ch))
#define DMA_CONBLK(ch)  REG(DMA_BASE(ch) + 0x04u)
#define DMA_ENABLE      REG(0x3F007FF0u)
#define DMA_TI          (1u << 3 | 1u << 6 | 1u << 8 | 5u << 16)    // wait for writes, DREQ 5 paces, source moves on
#define BUS(p)          ((uint32_t)(p) | 0xC0000000u)

// From the SMI's DMA reading a word to the word on the pins, in words: what its FIFO and the DMA hold. The start
// itself takes about a microsecond, or START_WORDS. Both as measured on the board by tools/pwm_output_check.py.
#define SMI_FIFO_WORDS  145u
#define START_WORDS     (96u / pulses)

typedef struct {
    uint32_t ti, src, dst, len, stride, next, pad[2];
} dma_cb_t;

static dma_cb_t cbs[2] __attribute__((section(".nocache"), aligned(32)));
static pwm_audio_status_t st = {.dma_channel = 0xFF};
static uint32_t pulses;
static bool streaming;
static uint32_t started_at_sets;

// The block takes a write into its own clock, and drops one that follows another too closely (STA's BERR), so
// each is read back until it is there.
static void put(volatile uint32_t *reg, uint32_t v) {
    const uint32_t want = reg == &PWM_CTL ? v & ~CTL_CLRF : v;      // CLRF reads 0
    for (uint32_t i = 0; i < 100u; i++) {
        *reg = v;
        __asm__ volatile("dsb" ::: "memory");
        (void)PWM_STA;      // a read takes long enough for the write to cross
        (void)PWM_STA;
        if (*reg == want) {
            return;
        }
        st.retries++;
    }
    st.failed = ((uint32_t)reg & 0xFFu) << 24 | (*reg & 0xFFFFFFu);
}

static void dma_stop(void) {
    if (st.dma_channel != 0xFF) {
        DMA_CS(st.dma_channel) = 1u << 31;
        board_delay_us(1);
    }
    put(&PWM_DMAC, 0);
}

void pwm_audio_hold(uint32_t duty) {
    put(&PWM_DAT(0), duty);
    put(&PWM_DAT(1), duty);
    put(&PWM_CTL, CTL_HOLD);
    if (streaming) {
        streaming = false;
        dma_stop();
    }
}

void pwm_audio_pulses(uint32_t p) {
    if (p != pulses) {
        pulses = p;
        if (streaming) {
            pwm_audio_hold(PWM_AUDIO_STEPS / 2u);
        }
        smi_out_pwm_clock(p * PWM_AUDIO_STEPS);
    }
}

void pwm_audio_open(uint32_t p) {
    if (st.dma_channel == 0xFF) {
        static const uint8_t prefer[] = {8, 9, 10, 11, 0};      // "lite" channels, which nothing else here takes
        uint32_t mask = mbox_dma_channels();
        for (uint32_t i = 0; i < sizeof(prefer) && st.dma_channel == 0xFF; i++) {
            if (mask >> prefer[i] & 1u) {
                st.dma_channel = prefer[i];
            }
        }
    }
    pulses = 0;
    pwm_audio_pulses(p);        // the clock, without which no write arrives
    put(&PWM_CTL, 0);
    put(&PWM_RNG(0), PWM_AUDIO_STEPS);
    put(&PWM_RNG(1), PWM_AUDIO_STEPS);
    pwm_audio_hold(0);
}

void pwm_audio_close(void) {
    pwm_audio_hold(0);
    put(&PWM_CTL, 0);
    smi_out_pwm_clock(0);
}

void pwm_audio_start(const uint32_t *ring, uint32_t duty) {
    uint32_t ch = st.dma_channel, frame_bytes = pulses * 8u, bytes = PWM_AUDIO_RING_FRAMES * frame_bytes;
    pwm_audio_hold(duty);
    if (ch == 0xFF) {
        return;
    }
    put(&PWM_CTL, CTL_HOLD | CTL_CLRF);
    DMA_ENABLE |= 1u << ch;
    uint32_t save = irq_global_disable();
    uint32_t at = smi_out_position() / SMI_FRAME_WORDS + 2u, t0 = board_micros();
    uint32_t first = at % PWM_AUDIO_RING_FRAMES * frame_bytes;
    cbs[0] = (dma_cb_t){DMA_TI, BUS((const uint8_t *)ring + first), PWM_FIFO_BUS, bytes - first, 0, BUS(&cbs[1]), {0, 0}};
    cbs[1] = (dma_cb_t){DMA_TI, BUS(ring), PWM_FIFO_BUS, bytes, 0, BUS(&cbs[1]), {0, 0}};
    __asm__ volatile("dsb" ::: "memory");
    put(&PWM_DMAC, DMAC_ON);
    DMA_CONBLK(ch) = BUS(&cbs[0]);
    DMA_CS(ch) = 1u << 28 | 8u << 20 | 8u << 16 | 7u;
    // The FIFO fills meanwhile. Switching the channels off and on starts their first pulse at once.
    int32_t late;
    while ((late = (int32_t)(smi_out_position() - at * SMI_FRAME_WORDS - SMI_FIFO_WORDS + START_WORDS)) < 0 && board_micros() - t0 < 200u) {
    }
    put(&PWM_CTL, 0);
    put(&PWM_CTL, CTL_STREAM);
    PWM_STA = STA_ERRORS;       // from here on they are the stream's, not a repeated write's
    irq_global_restore(save);
    streaming = true;
    started_at_sets = smi_out_clock_sets();
    st.start_words = (uint32_t)late;
    st.starts++;
}

bool pwm_audio_in_step(void) {
    return streaming && started_at_sets == smi_out_clock_sets();
}

void pwm_audio_status(pwm_audio_status_t *out) {
    st.sta = PWM_STA;
    PWM_STA = st.sta & STA_ERRORS;      // the next call gives what happened after this one
    *out = st;
}
