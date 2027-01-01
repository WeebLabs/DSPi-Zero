// PWM for DSPi's dimmed LEDs and outputs.
//
// The Pi's PWM block has two channels: one on GPIO 12 or 18, the other on GPIO 13 or 19. The first pin to ask
// for a channel gets it, at 20.35 kHz and 2048 steps, and costs the CPU nothing. PLLD clocks it, which
// nothing retunes. A PWM output slot (pwm_audio_pi.c) needs the whole block, and has it while it runs.
//
// Every other pin is switched by software at 2.34 kHz and DSPi's 4095 steps: the A53's virtual timer raises a
// fast interrupt (FIQ) at each edge. Nothing in the port masks FIQs, and pwm_fiq_a32.S wakes a little early
// and waits for the exact tick, so the pins keep time whatever the main loop and the other interrupts do.
//
// Each period switches on every pin that is not off, then switches each off at its level. Pins that are fully
// on or off need no edges, and with no other pin the timer stops.
//
// The main loop builds the next period's edges in the table the FIQ is not using, and the FIQ takes it up at
// the end of a period, so a pin never sees part of a change.

#include "pwm_pi.h"

#include <stddef.h>

#define PINS        28u
#define PERIOD_HZ   2400u       // the nearest whole number of ticks a step: 2, so 2344 Hz

#define GPSET0      (*(volatile uint32_t *)0x3F20001Cu)
#define GPCLR0      (*(volatile uint32_t *)0x3F200028u)
#define TIMER_CLOCK (*(volatile uint32_t *)0x40000000u)     // ARM local block: the timers' clock, 0 the crystal
#define TIMER_SCALE (*(volatile uint32_t *)0x40000008u)     // and its divider, 2^31 for none
#define CORE0_TIMERS (*(volatile uint32_t *)0x40000040u)    // ARM local block: core 0's timer interrupts
#define VIRTUAL_FIQ (1u << 7)

#define REG(a)      (*(volatile uint32_t *)(a))
#define PWM_CTL     REG(0x3F20C000u)
#define PWM_RNG(ch) REG(0x3F20C010u + 0x10u * (ch))
#define PWM_DAT(ch) REG(0x3F20C014u + 0x10u * (ch))
#define CTL_ON(ch)  (0x81u << (8u * (ch)))      // PWEN, and MSEN for one pulse a period
#define CM_PWMCTL   REG(0x3F1010A0u)
#define CM_PWMDIV   REG(0x3F1010A4u)
#define CM_PASSWD   (0x5Au << 24)
#define CM_ENAB     (1u << 4)
#define CM_KILL     (1u << 5)
#define CM_BUSY     (1u << 7)
#define SRC_PLLD    6u
#define BLOCK_DIV   12u         // 500 MHz to 41.67 MHz
#define BLOCK_STEPS 2048u
#define FSEL_OUTPUT 1u
#define FSEL_ALT0   4u          // GPIO 12 and 13
#define FSEL_ALT5   2u          // GPIO 18 and 19

typedef struct {
    uint32_t at, set, clr;      // timer ticks into the period, and the pins
} edge_t;

typedef struct {
    uint32_t count;
    edge_t edge[PINS + 1];
} table_t;

// Laid out for pwm_fiq_a32.S.
struct pwm_fiq {
    edge_t *edge, *end;             // the next edge, and the end of this period's
    table_t *volatile next;         // for the next period
    table_t *volatile table;        // this period's
    uint32_t base, period;          // ticks
    uint32_t spin, lead;            // an edge closer than spin is waited for; the timer fires lead early
    volatile uint32_t periods, edges, late, cycles;
} pwm_fiq;
_Static_assert(offsetof(struct pwm_fiq, cycles) == 44 && sizeof(edge_t) == 12, "pwm_fiq_a32.S");

static table_t tables[2];
static uint16_t levels[PINS];
static uint32_t pins, full = 4095;
static bool dirty, running;
static bool block_lent;
static uint32_t block_pins;     // those of pins that are on the PWM block

static inline void fiq_off(void) {
    __asm__ volatile("cpsid f" ::: "memory");
}
static inline void fiq_on(void) {
    __asm__ volatile("cpsie f" ::: "memory");
}
static inline void timer_ctl(uint32_t v) {
    __asm__ volatile("mcr p15, 0, %0, c14, c3, 1\n\tisb" ::"r"(v) : "memory");      // CNTV_CTL
}
static uint32_t timer_hz(void) {
    uint32_t hz;
    __asm__ volatile("mrc p15, 0, %0, c14, c0, 0" : "=r"(hz));                      // CNTFRQ
    return hz ? hz : 19200000u;
}

static bool block_pin(uint32_t gpio) {
    return gpio == 12u || gpio == 13u || gpio == 18u || gpio == 19u;
}

static void block_level(uint32_t gpio) {
    uint32_t level = levels[gpio], v = (level * BLOCK_STEPS + full / 2u) / full;
    PWM_DAT(gpio & 1u) = v > BLOCK_STEPS ? BLOCK_STEPS : v || !level ? v : 1u;     // the dimmest is not off
}

static void block_start(uint32_t gpio) {
    uint32_t ch = gpio & 1u;
    if (!block_pins) {
        CM_PWMCTL = CM_PASSWD | CM_KILL;
        for (uint32_t i = 0; i < 1000u && (CM_PWMCTL & CM_BUSY); i++) {}
        CM_PWMDIV = CM_PASSWD | BLOCK_DIV << 12;
        CM_PWMCTL = CM_PASSWD | SRC_PLLD;
        CM_PWMCTL = CM_PASSWD | SRC_PLLD | CM_ENAB;
        PWM_CTL = 0;
    }
    block_pins |= 1u << gpio;
    PWM_RNG(ch) = BLOCK_STEPS;
    block_level(gpio);
    PWM_CTL |= CTL_ON(ch);
}

static void block_stop(uint32_t gpio) {
    block_pins &= ~(1u << gpio);
    PWM_CTL &= ~CTL_ON(gpio & 1u);
    if (!block_pins) {
        CM_PWMCTL = CM_PASSWD | SRC_PLLD;
    }
}

uint32_t pwm_pi_claim(uint32_t gpio) {
    if (gpio >= PINS) {
        return 0;
    }
    if (block_pin(gpio) && !block_lent && !(block_pins & 0x41000u << (gpio & 1u))) {   // neither pin of its channel
        pins |= 1u << gpio;
        block_start(gpio);
        return gpio < 16u ? FSEL_ALT0 : FSEL_ALT5;
    }
    // Until the next pass the pin has the nearer rail.
    *(levels[gpio] * 2u > full ? &GPSET0 : &GPCLR0) = 1u << gpio;
    pins |= 1u << gpio;
    dirty = true;
    return FSEL_OUTPUT;
}

uint32_t pwm_pi_lend_block(bool lend) {
    uint32_t moved = lend ? block_pins : 0;
    block_lent = lend;
    for (uint32_t g = 0; g < PINS; g++) {
        if (moved >> g & 1u) {
            block_stop(g);
            dirty = true;
        }
    }
    return moved;
}

bool pwm_pi_release(uint32_t gpio) {
    if (gpio >= PINS || !(pins >> gpio & 1u)) {
        return false;
    }
    uint32_t keep = ~(1u << gpio);
    pins &= keep;
    if (block_pins >> gpio & 1u) {
        block_stop(gpio);
        return true;
    }
    dirty = true;
    fiq_off();
    for (uint32_t t = 0; t < 2; t++) {
        for (uint32_t i = 0; i < tables[t].count; i++) {
            tables[t].edge[i].set &= keep;
            tables[t].edge[i].clr &= keep;
        }
    }
    fiq_on();
    return true;
}

void pwm_pi_wrap(uint32_t wrap) {       // DSPi has one value, set before any level
    dirty |= wrap != full;
    full = wrap ? wrap : 1u;
}

void pwm_pi_level(uint32_t gpio, uint32_t level) {
    if (gpio >= PINS) {
        return;
    }
    levels[gpio] = (uint16_t)level;
    if (block_pins >> gpio & 1u) {
        block_level(gpio);
    } else {
        dirty = true;
    }
}

static void build(table_t *t, uint32_t ticks) {
    edge_t *e = t->edge;
    uint32_t n = 1;
    e[0] = (edge_t){0, 0, 0};
    for (uint32_t g = 0; g < PINS; g++) {
        uint32_t bit = 1u << g, level = levels[g];
        if (!(pins & ~block_pins & bit)) {
            continue;
        }
        if (!level) {
            e[0].clr |= bit;
            continue;
        }
        e[0].set |= bit;
        if (level >= full) {
            continue;
        }
        uint32_t at = level * ticks, i = n;
        while (e[i - 1u].at > at) {
            i--;
        }
        if (e[i - 1u].at == at) {
            e[i - 1u].clr |= bit;
            continue;
        }
        for (uint32_t k = n++; k > i; k--) {
            e[k] = e[k - 1u];
        }
        e[i] = (edge_t){at, 0, bit};
    }
    t->count = n;
}

void pwm_pi_poll(void) {
    if (!dirty || (running && pwm_fiq.next != pwm_fiq.table)) {
        return;     // nothing new, or the last change waits for the end of the period
    }
    dirty = false;
    uint32_t hz = timer_hz(), rate = PERIOD_HZ * full;
    uint32_t ticks = (hz + rate / 2u) / rate;
    ticks = ticks ? ticks : 1u;
    table_t *t = &tables[pwm_fiq.table == &tables[0]];
    build(t, ticks);
    if (t->count == 1u) {
        if (running) {
            fiq_off();
            timer_ctl(0);
            running = false;
            fiq_on();
        }
        GPSET0 = t->edge[0].set;
        GPCLR0 = t->edge[0].clr;
        return;
    }
    __asm__ volatile("" ::: "memory");      // the table before the pointer to it
    pwm_fiq.next = t;
    if (running) {
        return;
    }
    running = true;
    pwm_fiq.period = ticks * full;
    pwm_fiq.spin = hz / 1000000u;           // 1 us
    pwm_fiq.lead = hz / 3000000u;           // about what the FIQ takes to start
    pwm_fiq.table = t;
    pwm_fiq.edge = t->edge;
    pwm_fiq.end = t->edge + t->count;
    // A kernel.img starts with the timer divided down to 1 MHz, whatever CNTFRQ says. Nothing else uses it.
    TIMER_CLOCK = 0;
    TIMER_SCALE = 1u << 31;
    CORE0_TIMERS |= VIRTUAL_FIQ;
    uint32_t lo, hi;
    __asm__ volatile("isb\n\tmrrc p15, 1, %0, %1, c14" : "=r"(lo), "=r"(hi));       // CNTVCT
    pwm_fiq.base = lo;
    __asm__ volatile("mcr p15, 0, %0, c14, c3, 0" ::"r"(0) : "memory");             // CNTV_TVAL: due now
    timer_ctl(1);
    fiq_on();
}

void pwm_pi_status(pwm_pi_status_t *out) {
    out->periods = pwm_fiq.periods;
    out->edges = pwm_fiq.edges;
    out->late_ns = (uint32_t)((uint64_t)pwm_fiq.late * 1000000000u / timer_hz());
    pwm_fiq.late = 0;
    out->block_pins = block_pins;
    out->cycles = pwm_fiq.cycles;
}
