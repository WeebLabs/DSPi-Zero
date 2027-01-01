// Implementations behind the pico_shim headers: real time, interrupt masking and barriers on the BCM
// system timer and CPSR, output rings drained by the system timer instead of PIO and DMA, and inert
// stand-ins for the remaining RP2350 peripherals.

#include <stdarg.h>
#include <stdio.h>
#include <string.h>

#include "pico.h"
#include "pico/bootrom.h"
#include "pico/multicore.h"
#include "pico/time.h"
#include "pico/unique_id.h"
#include "hardware/adc.h"
#include "hardware/clocks.h"
#include "hardware/dma.h"
#include "hardware/flash.h"
#include "../z4/card_store.h"
#include "hardware/gpio.h"
#include "hardware/i2c.h"
#include "hardware/irq.h"
#include "hardware/pio.h"
#include "hardware/pwm.h"
#include "../z4/pwm_audio_mod.h"
#include "../z4/pwm_audio_pi.h"
#include "../z4/pwm_pi.h"
#include "../z4/z4.h"
#include "hardware/structs/bus_ctrl.h"
#include "hardware/structs/nvic.h"
#include "hardware/sync.h"
#include "hardware/vreg.h"
#include "hardware/watchdog.h"
#include "pico/audio_spdif.h"
#include "pico/audio_i2s_multi.h"
#include "pico/audio_pwm_multi.h"

#include "tusb.h"
#include "board.h"
#include "mbox.h"
#include "smi_out.h"
#include "adat_output.h"
#include "i2s_input.h"
#include "irq.h"
#include "uart.h"
#include "../z4/i2s_input_pi.h"
#include "../z4/adat_input_pi.h"

// After the Pi's uart.h: this one renames the SDK's uart_init.
#include "hardware/uart.h"

#include "broadcom/defines.h"

// ---------------------------------------------------------------------------------------------------
// panic

void panic(const char *fmt, ...) {
    char buf[160];
    va_list ap;
    va_start(ap, fmt);
    vsnprintf(buf, sizeof(buf), fmt, ap);
    va_end(ap);
    save_and_disable_interrupts();
    if (uart_ready()) {
        uart_set_buffered(0);
        uart_puts("\nPANIC: ");
        uart_puts(buf);
        uart_puts("\n");
    }
    for (;;) {
        board_led_write(1);
        board_delay_us(250000);
        board_led_write(0);
        board_delay_us(250000);
    }
}

void panic_unsupported(void) {
    panic("unsupported");
}

// A failed assert in DSPi or the SDK shim stops with the panic LED pattern instead of newlib's abort().
void __assert_func(const char *file, int line, const char *func, const char *expr) {
    (void)func;
    panic("assert %s at %s:%d", expr, file, line);
}

// stdout and stderr go to the bring-up UART, so DSPi's printf diagnostics appear in the log.
int _write(int fd, const char *buf, int len) {
    (void)fd;
    if (uart_ready()) {
        for (int i = 0; i < len; i++) {
            uart_putc(buf[i]);      // adds the CR before each LF
        }
    }
    return len;
}

// ---------------------------------------------------------------------------------------------------
// Time: the BCM 1 MHz free-running system timer

uint32_t time_us_32(void) {
    return SYSTMR->CLO;
}

uint64_t time_us_64(void) {
    uint32_t hi, lo;
    do {
        hi = SYSTMR->CHI;
        lo = SYSTMR->CLO;
    } while (hi != SYSTMR->CHI);
    return ((uint64_t)hi << 32) | lo;
}

void busy_wait_us_32(uint32_t delay_us) {
    uint32_t start = time_us_32();
    while (time_us_32() - start < delay_us) {}
}

void busy_wait_us(uint64_t delay_us) {
    uint64_t start = time_us_64();
    while (time_us_64() - start < delay_us) {}
}

void busy_wait_ms(uint32_t delay_ms) {
    busy_wait_us((uint64_t)delay_ms * 1000u);
}

timer_hw_t pico_shim_timer_hw;
watchdog_hw_t pico_shim_watchdog_hw;
bus_ctrl_hw_t pico_shim_bus_ctrl_hw;

void watchdog_reboot(uint32_t pc, uint32_t sp, uint32_t delay_ms) {
    (void)pc, (void)sp;
    card_store_sync();
    busy_wait_ms(delay_ms);
    board_reboot();
}

int hardware_alarm_claim_unused(bool required) {
    (void)required;
    return -1;      // no RP2350 alarms; DSPi's flash stall pump does without, and no flash write stalls here
}

uint hardware_alarm_get_irq_num(uint alarm_num) {
    return alarm_num;
}

// ---------------------------------------------------------------------------------------------------
// Spin locks (single core, so they only mask interrupts; see sync.h)

static spin_lock_t spin_locks[32];

spin_lock_t *spin_lock_instance(uint lock_num) {
    return &spin_locks[lock_num & 31u];
}

uint spin_lock_claim_unused(bool required) {
    static uint next = 16;
    (void)required;
    return next < 32u ? next++ : 31u;
}

// ---------------------------------------------------------------------------------------------------
// RP2350 interrupt controller: only the GPIO bank's and UART 0's interrupts have a counterpart here

typedef struct {
    uint num, pi;           // the RP2350's number, and the BCM2837's
    irq_handler_t handler;
    bool on;
} irq_map_t;
static irq_map_t irq_map[] = {{IO_IRQ_BANK0, 49, 0, false}, {UART0_IRQ, 57, 0, false}};

static irq_map_t *irq_mapped(uint num) {
    for (uint i = 0; i < sizeof(irq_map) / sizeof(irq_map[0]); i++) {
        if (irq_map[i].num == num) {
            return &irq_map[i];
        }
    }
    return 0;
}

void irq_set_exclusive_handler(uint num, irq_handler_t handler) {
    irq_map_t *m = irq_mapped(num);
    if (m) {
        m->handler = handler;
        irq_set_handler(m->pi, handler);
    }
}
void irq_add_shared_handler(uint num, irq_handler_t handler, uint8_t order_priority) {
    (void)num, (void)handler, (void)order_priority;
}
void irq_remove_handler(uint num, irq_handler_t handler) {
    irq_map_t *m = irq_mapped(num);
    if (m && handler == m->handler) {
        irq_set_exclusive_handler(num, 0);
    }
}
void irq_set_enabled(uint num, bool enabled) {
    irq_map_t *m = irq_mapped(num);
    if (m) {
        m->on = enabled && m->handler;
        (m->on ? irq_enable : irq_disable)(m->pi);
    }
}
bool irq_is_enabled(uint num) {
    irq_map_t *m = irq_mapped(num);
    return m && m->on;
}
void irq_set_priority(uint num, uint8_t hardware_priority) {
    (void)num, (void)hardware_priority;
}
void irq_set_mask_enabled(uint32_t mask, bool enabled) {
    (void)mask, (void)enabled;
}
void irq_set_pending(uint num) {
    (void)num;
}

// ---------------------------------------------------------------------------------------------------
// DMA: register stand-in, claim bookkeeping, no transfers

dma_hw_t pico_shim_dma_hw;
static uint16_t dma_claimed;

void dma_channel_claim(uint channel) {
    dma_claimed |= (uint16_t)(1u << (channel & 15u));
}
void dma_channel_unclaim(uint channel) {
    dma_claimed &= (uint16_t)~(1u << (channel & 15u));
}
bool dma_channel_is_claimed(uint channel) {
    return (dma_claimed >> (channel & 15u)) & 1u;
}
int dma_claim_unused_channel(bool required) {
    for (uint ch = 0; ch < NUM_DMA_CHANNELS; ch++) {
        if (!dma_channel_is_claimed(ch)) {
            dma_channel_claim(ch);
            return (int)ch;
        }
    }
    if (required) {
        panic("no DMA channel");
    }
    return -1;
}
dma_channel_config dma_channel_get_default_config(uint channel) {
    dma_channel_config c = {.ctrl = 1u | (2u << 2) | 0x10u | (0x3fu << 17) | ((channel & 15u) << 13)};
    return c;
}
dma_channel_config dma_get_channel_config(uint channel) {
    dma_channel_config c = {.ctrl = pico_shim_dma_hw.ch[channel & 15u].al1_ctrl};
    return c;
}
void dma_channel_set_config(uint channel, const dma_channel_config *config, bool trigger) {
    (void)trigger;
    pico_shim_dma_hw.ch[channel & 15u].al1_ctrl = config->ctrl;
}
void dma_channel_configure(uint channel, const dma_channel_config *config, volatile void *write_addr,
                           const volatile void *read_addr, uint32_t transfer_count, bool trigger) {
    (void)trigger;
    dma_channel_hw_t *ch = &pico_shim_dma_hw.ch[channel & 15u];
    ch->al1_ctrl = config->ctrl;
    ch->write_addr = (uint32_t)(uintptr_t)write_addr;
    ch->read_addr = (uint32_t)(uintptr_t)read_addr;
    ch->transfer_count = transfer_count;
}
void dma_channel_set_read_addr(uint channel, const volatile void *read_addr, bool trigger) {
    (void)trigger;
    pico_shim_dma_hw.ch[channel & 15u].read_addr = (uint32_t)(uintptr_t)read_addr;
}
void dma_channel_set_write_addr(uint channel, volatile void *write_addr, bool trigger) {
    (void)trigger;
    pico_shim_dma_hw.ch[channel & 15u].write_addr = (uint32_t)(uintptr_t)write_addr;
}
void dma_channel_set_trans_count(uint channel, uint32_t trans_count, bool trigger) {
    (void)trigger;
    pico_shim_dma_hw.ch[channel & 15u].transfer_count = trans_count;
}
void dma_channel_start(uint channel) {
    (void)channel;
}
void dma_channel_abort(uint channel) {
    (void)channel;
}
bool dma_channel_is_busy(uint channel) {
    (void)channel;
    return false;
}
void dma_channel_set_irq0_enabled(uint channel, bool enabled) {
    (void)channel, (void)enabled;
}
void dma_channel_set_irq1_enabled(uint channel, bool enabled) {
    (void)channel, (void)enabled;
}
void dma_start_channel_mask(uint32_t chan_mask) {
    (void)chan_mask;
}

// ---------------------------------------------------------------------------------------------------
// PIO: register stand-ins, no state machines. DSPi's I2S receiver on pio2 is z4/i2s_input_pi.c, and its
// ADAT receiver on pio1 SM 2 is z4/adat_input_pi.c.

pio_hw_t pico_shim_pio_hw[3];
static uint8_t pio_sm_claimed[3];

uint pio_add_program(PIO pio, const pio_program_t *program) {
    (void)pio, (void)program;
    return 0;
}
uint pio_add_program_at_offset(PIO pio, const pio_program_t *program, uint offset) {
    (void)pio, (void)program;
    return offset;
}
void pio_remove_program(PIO pio, const pio_program_t *program, uint loaded_offset) {
    (void)pio, (void)program, (void)loaded_offset;
}
bool pio_can_add_program(PIO pio, const pio_program_t *program) {
    (void)pio, (void)program;
    return true;
}
int pio_sm_init(PIO pio, uint sm, uint initial_pc, const pio_sm_config *config) {
    (void)pio, (void)sm, (void)initial_pc, (void)config;
    return 0;
}
static void shim_adat_enable(bool on);

void pio_sm_set_enabled(PIO pio, uint sm, bool enabled) {
    if (PIO_NUM(pio) == 1u && sm == 1u) {
        shim_adat_enable(enabled);  // the ADAT output's state machine
    }
    if (PIO_NUM(pio) == 1u && sm == 2u) {
        adat_input_pi_enable(enabled);  // the ADAT receiver's
    }
    if (enabled) {
        pio->ctrl |= 1u << sm;
    } else {
        pio->ctrl &= ~(1u << sm);
    }
}
void pio_set_sm_mask_enabled(PIO pio, uint32_t mask, bool enabled) {
    if (enabled) {
        pio->ctrl |= mask & 0xfu;
    } else {
        pio->ctrl &= ~(mask & 0xfu);
    }
}
void pio_enable_sm_mask_in_sync(PIO pio, uint32_t mask) {
    pio->ctrl |= mask & 0xfu;
    if (PIO_NUM(pio) == 2u && (mask & 0xfu)) {
        i2s_input_pi_enable();
    }
}
void pio_sm_restart(PIO pio, uint sm) {
    (void)pio, (void)sm;
}
void pio_sm_clkdiv_restart(PIO pio, uint sm) {
    (void)pio, (void)sm;
}
void pio_sm_set_clkdiv_int_frac(PIO pio, uint sm, uint16_t div_int, uint8_t div_frac) {
    (void)pio, (void)sm, (void)div_int, (void)div_frac;
}
void pio_sm_set_clkdiv(PIO pio, uint sm, float div) {
    (void)pio, (void)sm, (void)div;
}
void pio_gpio_init(PIO pio, uint pin) {
    gpio_set_function(pin, (gpio_function_t)pio_get_funcsel(pio));
}
int pio_sm_set_consecutive_pindirs(PIO pio, uint sm, uint pin_base, uint pin_count, bool is_out) {
    (void)pio, (void)sm, (void)pin_base, (void)pin_count, (void)is_out;
    return 0;
}
void pio_sm_set_pins(PIO pio, uint sm, uint32_t pin_values) {
    (void)pio, (void)sm, (void)pin_values;
}
void pio_sm_set_pins_with_mask(PIO pio, uint sm, uint32_t pin_values, uint32_t pin_mask) {
    (void)pio, (void)sm, (void)pin_values, (void)pin_mask;
}
void pio_sm_set_pindirs_with_mask(PIO pio, uint sm, uint32_t pin_dirs, uint32_t pin_mask) {
    (void)pio, (void)sm, (void)pin_dirs, (void)pin_mask;
}
void pio_sm_clear_fifos(PIO pio, uint sm) {
    (void)pio, (void)sm;
}
void pio_sm_drain_tx_fifo(PIO pio, uint sm) {
    (void)pio, (void)sm;
}
void pio_sm_exec(PIO pio, uint sm, uint instr) {
    // The ADAT receiver's `set y, n` is its cell, which sets the rate it reads the line at.
    if (PIO_NUM(pio) == 1u && sm == 2u && (instr & 0xE0E0u) == 0xE040u) {
        adat_input_pi_set_y(instr & 0x1Fu);
    }
}
void pio_sm_exec_wait_blocking(PIO pio, uint sm, uint instr) {
    (void)pio, (void)sm, (void)instr;
}
void pio_sm_claim(PIO pio, uint sm) {
    pio_sm_claimed[PIO_NUM(pio)] |= (uint8_t)(1u << sm);
}
void pio_sm_unclaim(PIO pio, uint sm) {
    pio_sm_claimed[PIO_NUM(pio)] &= (uint8_t)~(1u << sm);
    if (PIO_NUM(pio) == 2u && pio_sm_claimed[2] == 0u) {
        i2s_input_pi_release();
    }
}
bool pio_sm_is_claimed(PIO pio, uint sm) {
    return (pio_sm_claimed[PIO_NUM(pio)] >> sm) & 1u;
}
int pio_claim_unused_sm(PIO pio, bool required) {
    for (uint sm = 0; sm < NUM_PIO_STATE_MACHINES; sm++) {
        if (!pio_sm_is_claimed(pio, sm)) {
            pio_sm_claim(pio, sm);
            return (int)sm;
        }
    }
    if (required) {
        panic("no PIO state machine");
    }
    return -1;
}
uint pio_sm_get_pc(PIO pio, uint sm) {
    (void)pio, (void)sm;
    return 0;
}
void pio_sm_put(PIO pio, uint sm, uint32_t data) {
    (void)pio, (void)sm, (void)data;
}
uint32_t pio_sm_get(PIO pio, uint sm) {
    (void)pio, (void)sm;
    return 0;
}
bool pio_sm_is_rx_fifo_empty(PIO pio, uint sm) {
    (void)pio, (void)sm;
    return true;
}
bool pio_sm_is_tx_fifo_full(PIO pio, uint sm) {
    (void)pio, (void)sm;
    return false;
}
uint pio_sm_get_rx_fifo_level(PIO pio, uint sm) {
    (void)pio, (void)sm;
    return 0;
}
uint pio_sm_get_tx_fifo_level(PIO pio, uint sm) {
    (void)pio, (void)sm;
    return 0;
}
// PIO IRQ 7 on pio2 is the I2S receiver's framing slip (i2s_input.c's I2S_RX_SLIP_IRQ).
bool pio_interrupt_get(PIO pio, uint pio_interrupt_num) {
    return PIO_NUM(pio) == 2u && pio_interrupt_num == 7u && i2s_input_pi_slipped();
}
void pio_interrupt_clear(PIO pio, uint pio_interrupt_num) {
    if (PIO_NUM(pio) == 2u && pio_interrupt_num == 7u) {
        i2s_input_pi_clear_slip();
    }
}
int pio_set_gpio_base(PIO pio, uint gpio_base) {
    (void)pio, (void)gpio_base;
    return 0;
}
uint pio_get_gpio_base(PIO pio) {
    (void)pio;
    return 0;
}

// ---------------------------------------------------------------------------------------------------
// GPIO: the RP2350's calls on the BCM2837's GPIO block. The function and direction are remembered as
// DSPi set them. A call reaches the pin only while it is SIO and a plain input or output in GPFSEL, so a
// pin that the SMI, PCM block or a GPCLK holds (an ALT function) is never touched. GPIO 0 and 1 are kept
// for a HAT's ID EEPROM. gpio_get() reads the pin's level, as on the RP2350.

#define GPIO_REG(off) (*(volatile uint32_t *)(0x3F200000u + (off)))
#define GPSET0 0x1Cu
#define GPCLR0 0x28u
#define GPLEV0 0x34u
#define GPEDS0 0x40u
#define GPREN0 0x4Cu
#define GPFEN0 0x58u
#define GPPUD 0x94u
#define GPPUDCLK0 0x98u

static uint8_t gpio_fn[NUM_BANK0_GPIOS];
static uint64_t gpio_out_dir, gpio_out_level;

static inline uint gpio_idx(uint gpio) {
    return gpio < NUM_BANK0_GPIOS ? gpio : NUM_BANK0_GPIOS - 1u;
}

#define FSEL_ALT0 4u
#define FSEL_ALT5 2u

static inline uint32_t gpio_fsel(uint gpio) {
    return GPIO_REG(4u * (gpio / 10u)) >> (3u * (gpio % 10u)) & 7u;
}

static void gpio_set_fsel(uint gpio, uint32_t fsel) {
    uint32_t reg = 4u * (gpio / 10u), shift = 3u * (gpio % 10u);
    uint32_t save = save_and_disable_interrupts();
    GPIO_REG(reg) = (GPIO_REG(reg) & ~(7u << shift)) | fsel << shift;
    restore_interrupts(save);
}

// The function that puts a pin on the PWM block.
static uint32_t pwm_block_fsel(uint gpio) {
    return gpio == 12u || gpio == 13u ? FSEL_ALT0 : gpio == 18u || gpio == 19u ? FSEL_ALT5 : 0xFFu;
}

// True when DSPi may drive this pin: a header GPIO it holds as SIO that no block has taken.
static bool gpio_general(uint gpio) {
    return gpio >= 2u && gpio <= 27u && gpio_fn[gpio] == GPIO_FUNC_SIO && gpio_fsel(gpio) <= 1u;
}

// GPFSEL to input or output, if the pin is still a plain input or output when interrupts are off.
static void gpio_apply_dir(uint gpio, bool out) {
    uint32_t reg = 4u * (gpio / 10u), shift = 3u * (gpio % 10u);
    uint32_t save = save_and_disable_interrupts();
    uint32_t v = GPIO_REG(reg);
    if ((v >> shift & 7u) <= 1u) {
        GPIO_REG(reg) = (v & ~(7u << shift)) | ((out ? 1u : 0u) << shift);
    }
    restore_interrupts(save);
}

// The BCM2837's pull sequence: the control, a wait, a clock to the pin, a wait, then both cleared.
static void gpio_apply_pull(uint gpio, uint32_t pud) {
    if (gpio < 2u || gpio > 27u || (gpio_fsel(gpio) > 1u && gpio_fn[gpio] != GPIO_FUNC_UART)) {
        return;
    }
    uint32_t save = save_and_disable_interrupts();
    GPIO_REG(GPPUD) = pud;
    board_delay_us(1);
    GPIO_REG(GPPUDCLK0) = 1u << gpio;
    board_delay_us(1);
    GPIO_REG(GPPUD) = 0;
    GPIO_REG(GPPUDCLK0) = 0;
    restore_interrupts(save);
}

void gpio_init(uint gpio) {
    gpio_set_dir(gpio, GPIO_IN);
    gpio_put(gpio, 0);
    gpio_set_function(gpio, GPIO_FUNC_SIO);
}
void gpio_deinit(uint gpio) {
    gpio_set_function(gpio, GPIO_FUNC_NULL);
}
void gpio_set_function(uint gpio, gpio_function_t fn) {
    bool was = gpio < NUM_BANK0_GPIOS && gpio_general(gpio);
    bool was_i2c = gpio_fn[gpio_idx(gpio)] == GPIO_FUNC_I2C;
    bool was_pwm = gpio_fn[gpio_idx(gpio)] == GPIO_FUNC_PWM;
    if (was_pwm && (pwm_pi_release(gpio) || gpio_fsel(gpio) == pwm_block_fsel(gpio))) {
        gpio_set_fsel(gpio, 0);     // a dimmed pin, or a PWM output slot's
    }
    gpio_fn[gpio_idx(gpio)] = (uint8_t)fn;
    // BSC1 on GPIO 2 and 3, and the boot log's UART, which gives GPIO 14 and 15 up when DSPi takes them.
    if ((gpio == 2u || gpio == 3u) && (fn == GPIO_FUNC_I2C || was_i2c)) {
        gpio_set_fsel(gpio, fn == GPIO_FUNC_I2C ? FSEL_ALT0 : 0);
    } else if ((gpio == 14u || gpio == 15u) && (fn == GPIO_FUNC_SIO || fn == GPIO_FUNC_PWM) && gpio_fsel(gpio) == FSEL_ALT0) {
        gpio_set_fsel(gpio, 0);
    } else if ((gpio == 14u || gpio == 15u) && fn == GPIO_FUNC_UART) {
        gpio_set_fsel(gpio, FSEL_ALT0);     // and left so after, for the log
    }
    if (gpio >= NUM_BANK0_GPIOS) {
        return;
    }
    if (fn == GPIO_FUNC_PWM && gpio >= 2u && gpio <= 27u && gpio_fsel(gpio) <= 1u) {
        gpio_set_fsel(gpio, pwm_pi_claim(gpio));
    } else if (gpio_general(gpio)) {
        if (gpio_get_dir(gpio)) {
            GPIO_REG((gpio_out_level >> gpio & 1u) ? GPSET0 : GPCLR0) = 1u << gpio;
        }
        gpio_apply_dir(gpio, gpio_get_dir(gpio));
    } else if (was) {
        gpio_apply_dir(gpio, false);    // left SIO: back to an input
    }
}
gpio_function_t gpio_get_function(uint gpio) {
    // The table starts zeroed, but the RP2350 resets every pin to NULL.
    uint8_t fn = gpio_fn[gpio_idx(gpio)];
    return fn ? (gpio_function_t)fn : GPIO_FUNC_NULL;
}
void gpio_set_dir(uint gpio, bool out) {
    uint64_t bit = 1ull << gpio_idx(gpio);
    gpio_out_dir = out ? (gpio_out_dir | bit) : (gpio_out_dir & ~bit);
    if (gpio < NUM_BANK0_GPIOS && gpio_general(gpio)) {
        gpio_apply_dir(gpio, out);
    }
}
bool gpio_get_dir(uint gpio) {
    return (gpio_out_dir >> gpio_idx(gpio)) & 1u;
}
void gpio_put(uint gpio, bool value) {
    uint64_t bit = 1ull << gpio_idx(gpio);
    gpio_out_level = value ? (gpio_out_level | bit) : (gpio_out_level & ~bit);
    if (gpio < NUM_BANK0_GPIOS && gpio_general(gpio)) {
        GPIO_REG(value ? GPSET0 : GPCLR0) = 1u << gpio;
    }
}
bool gpio_get(uint gpio) {
    if (gpio <= 27u) {
        return (GPIO_REG(GPLEV0) >> gpio) & 1u;
    }
    return (gpio_out_level >> gpio_idx(gpio)) & 1u;
}
void gpio_pull_up(uint gpio) {
    gpio_apply_pull(gpio, 2u);
}
void gpio_pull_down(uint gpio) {
    gpio_apply_pull(gpio, 1u);
}
void gpio_disable_pulls(uint gpio) {
    gpio_apply_pull(gpio, 0u);
}
void gpio_set_input_enabled(uint gpio, bool enabled) {
    (void)gpio, (void)enabled;
}

// Pin edges, for DSPi's IR receiver

void gpio_set_irq_enabled(uint gpio, uint32_t event_mask, bool enabled) {
    if (gpio > 27u || (enabled && !gpio_general(gpio))) {
        return;
    }
    uint32_t bit = 1u << gpio;
    uint32_t save = save_and_disable_interrupts();
    if (event_mask & GPIO_IRQ_EDGE_RISE) {
        GPIO_REG(GPREN0) = enabled ? GPIO_REG(GPREN0) | bit : GPIO_REG(GPREN0) & ~bit;
    }
    if (event_mask & GPIO_IRQ_EDGE_FALL) {
        GPIO_REG(GPFEN0) = enabled ? GPIO_REG(GPFEN0) | bit : GPIO_REG(GPFEN0) & ~bit;
    }
    GPIO_REG(GPEDS0) = bit;
    restore_interrupts(save);
}
void gpio_acknowledge_irq(uint gpio, uint32_t event_mask) {
    (void)event_mask;
    if (gpio <= 27u) {
        GPIO_REG(GPEDS0) = 1u << gpio;
    }
}

// ---------------------------------------------------------------------------------------------------
// Clocks: the RP2350 frequencies DSPi sets up, reported back for its divider arithmetic

uint32_t clock_get_hz(clock_handle_t clock) {
    switch (clock) {
    case clk_sys:
    case clk_peri:
        return SHIM_CLK_SYS_HZ;
    case clk_ref:
        return 12000000u;
    case clk_usb:
    case clk_adc:
        return 48000000u;
    default:
        return 0;
    }
}
uint32_t frequency_count_khz(uint src) {
    (void)src;
    return SHIM_CLK_SYS_HZ / 1000u;
}
bool set_sys_clock_hz(uint32_t freq_hz, bool required) {
    (void)required;
    return freq_hz == SHIM_CLK_SYS_HZ;
}
bool set_sys_clock_khz(uint32_t freq_khz, bool required) {
    return set_sys_clock_hz(freq_khz * 1000u, required);
}
void set_sys_clock_pll(uint32_t vco_freq, uint post_div1, uint post_div2) {
    (void)vco_freq, (void)post_div1, (void)post_div2;
}
bool check_sys_clock_hz(uint32_t freq_hz, uint *vco_freq_out, uint *post_div1_out, uint *post_div2_out) {
    (void)vco_freq_out, (void)post_div1_out, (void)post_div2_out;
    return freq_hz == SHIM_CLK_SYS_HZ;
}
void clock_gpio_init_int_frac8(uint gpio, uint src, uint32_t div_int, uint8_t div_frac) {
    (void)gpio, (void)src, (void)div_int, (void)div_frac;
}
void clock_gpio_init_int_frac16(uint gpio, uint src, uint32_t div_int, uint16_t div_frac) {
    (void)gpio, (void)src, (void)div_int, (void)div_frac;
}
void clock_gpio_init(uint gpio, uint src, float div) {
    (void)gpio, (void)src, (void)div;
}

// ---------------------------------------------------------------------------------------------------
// ADC, regulator, multicore, boot ROM, board ID

static uint adc_input;

void adc_init(void) {}
void adc_gpio_init(uint gpio) {
    (void)gpio;
}
void adc_select_input(uint input) {
    adc_input = input;
}
uint adc_get_selected_input(void) {
    return adc_input;
}
void adc_set_temp_sensor_enabled(bool enable) {
    (void)enable;
}
// The sensor's code for 27 C: 0.706 V on a 3.3 V, 12-bit scale.
#define ADC_TEMP_27C_CODE 876u

uint16_t adc_read(void) {
    return adc_input == ADC_TEMPERATURE_CHANNEL_NUM ? ADC_TEMP_27C_CODE : 0;
}
void adc_set_round_robin(uint input_mask) {
    (void)input_mask;
}
void adc_fifo_setup(bool en, bool dreq_en, uint16_t dreq_thresh, bool err_in_fifo, bool byte_shift) {
    (void)en, (void)dreq_en, (void)dreq_thresh, (void)err_in_fifo, (void)byte_shift;
}
void adc_run(bool run) {
    (void)run;
}
void adc_set_clkdiv(float clkdiv) {
    (void)clkdiv;
}

static enum vreg_voltage vreg_level = VREG_VOLTAGE_DEFAULT;

void vreg_set_voltage(enum vreg_voltage voltage) {
    vreg_level = voltage;
}
enum vreg_voltage vreg_get_voltage(void) {
    return vreg_level;
}
void vreg_disable_voltage_limit(void) {}

void multicore_launch_core1(void (*entry)(void)) {
    (void)entry;
}
void multicore_reset_core1(void) {}
void multicore_lockout_victim_init(void) {}
bool multicore_lockout_victim_is_initialized(uint core_num) {
    (void)core_num;
    return false;
}
void multicore_lockout_start_blocking(void) {}
bool multicore_lockout_start_timeout_us(uint64_t timeout_us) {
    (void)timeout_us;
    return true;
}
void multicore_lockout_end_blocking(void) {}
bool multicore_lockout_end_timeout_us(uint64_t timeout_us) {
    (void)timeout_us;
    return true;
}
void multicore_fifo_push_blocking(uint32_t data) {
    (void)data;
}
uint32_t multicore_fifo_pop_blocking(void) {
    return 0;
}
bool multicore_fifo_rvalid(void) {
    return false;
}
bool multicore_fifo_wready(void) {
    return true;
}
void multicore_fifo_drain(void) {}

void reset_usb_boot(uint32_t usb_activity_gpio_pin_mask, uint32_t disable_interface_mask) {
    (void)usb_activity_gpio_pin_mask, (void)disable_interface_mask;
    card_store_sync();
    irq_global_disable();
    tud_disconnect();
    board_delay_us(50000);
    update_drive_arm();
    board_reboot();
}
void rom_reset_usb_boot(uint32_t usb_activity_gpio_pin_mask, uint32_t disable_interface_mask) {
    reset_usb_boot(usb_activity_gpio_pin_mask, disable_interface_mask);
}

void pico_get_unique_board_id(pico_unique_board_id_t *id_out) {
    uint64_t serial = mbox_board_serial();
    for (int i = 0; i < PICO_UNIQUE_BOARD_ID_SIZE_BYTES; i++) {
        id_out->id[i] = (uint8_t)(serial >> (56 - 8 * i));
    }
}

void pico_get_unique_board_id_string(char *id_out, uint len) {
    pico_unique_board_id_t id;
    pico_get_unique_board_id(&id);
    uint n = 0;
    for (int i = 0; i < PICO_UNIQUE_BOARD_ID_SIZE_BYTES && n + 2 < len; i++) {
        static const char hex[] = "0123456789ABCDEF";
        id_out[n++] = hex[id.id[i] >> 4];
        id_out[n++] = hex[id.id[i] & 0xfu];
    }
    if (len) {
        id_out[n] = '\0';
    }
}

bool stdio_init_all(void) {
    return true;
}

// ---------------------------------------------------------------------------------------------------
// Flash: a RAM window over the top of a 4 MB part (see pico/platform.h), kept on the SD card by
// z4/card_store.c in the background. DSPI_PLATFORM_LIVE_FLASH tells DSPi that its writes disturb nothing.

uint8_t pico_shim_flash_window[PICO_SHIM_FLASH_WINDOW_BYTES] __attribute__((aligned(FLASH_SECTOR_SIZE)));
nvic_hw_t pico_shim_nvic_hw;

static uint8_t *flash_window_ptr(uint32_t flash_offs, size_t count) {
    const uint32_t base = PICO_FLASH_SIZE_BYTES - PICO_SHIM_FLASH_WINDOW_BYTES;
    if (flash_offs < base || count > PICO_FLASH_SIZE_BYTES - flash_offs) {
        panic("flash 0x%lx+%u outside the RAM window", (unsigned long)flash_offs, (unsigned)count);
    }
    return &pico_shim_flash_window[flash_offs - base];
}

void pico_shim_flash_init(void) {
    memset(pico_shim_flash_window, 0xff, sizeof(pico_shim_flash_window));
    card_store_init(pico_shim_flash_window, sizeof(pico_shim_flash_window));
}

// With the card's queue full, which takes a card that has stopped writing, an erase or program does nothing.
// DSPi reads back what it wrote and reports the save as failed.
void flash_range_erase(uint32_t flash_offs, size_t count) {
    if ((flash_offs | count) & (FLASH_SECTOR_SIZE - 1u)) {
        panic("flash erase not sector aligned");
    }
    uint8_t *dst = flash_window_ptr(flash_offs, count);
    if (!card_store_room(count)) {
        return;
    }
    for (size_t i = 0; i < count; i += FLASH_PAGE_SIZE) {
        const uint32_t *w = (const uint32_t *)(const void *)(dst + i);
        size_t k = 0;
        while (k < FLASH_PAGE_SIZE / 4u && w[k] == 0xffffffffu) {
            k++;
        }
        if (k < FLASH_PAGE_SIZE / 4u) {     // a blank page needs no write
            memset(dst + i, 0xff, FLASH_PAGE_SIZE);
            card_store_changed((uint32_t)(dst + i - pico_shim_flash_window), FLASH_PAGE_SIZE);
        }
    }
}

void flash_range_program(uint32_t flash_offs, const uint8_t *data, size_t count) {
    if ((flash_offs | count) & (FLASH_PAGE_SIZE - 1u)) {
        panic("flash program not page aligned");
    }
    uint8_t *dst = flash_window_ptr(flash_offs, count);
    if (!card_store_room(count)) {
        return;
    }
    for (size_t i = 0; i < count; i++) {
        dst[i] &= data[i];      // programming only clears bits
    }
    card_store_changed((uint32_t)(dst - pico_shim_flash_window), count);
}

// ---------------------------------------------------------------------------------------------------
// PWM: z4/pwm_pi.c. The UART is z4/uart_ctrl_pi.c, and I2C z4/i2c_pi.c

void pwm_set_wrap(uint slice_num, uint16_t wrap) {
    (void)slice_num;
    pwm_pi_wrap(wrap);
}
void pwm_set_clkdiv(uint slice_num, float divider) {
    (void)slice_num, (void)divider;
}
void pwm_set_gpio_level(uint gpio, uint16_t level) {
    pwm_pi_level(gpio, level);
}
void pwm_set_enabled(uint slice_num, bool enabled) {
    (void)slice_num, (void)enabled;
}

// ---------------------------------------------------------------------------------------------------
// Output slot rings, drained by the system timer

// Output clock: frames taken from the slot rings since boot. Once the SMI runs it is the composer's frame
// count: the composer is what reads the rings, so DSPi's fill and underrun accounting see the real reader,
// and every ring and the USB consumer follow the output hardware. Before that it runs from the system
// timer. Every output runs at one rate, as on the RP2350.
static uint32_t oc_frames, oc_last_us, oc_frac, oc_freq = 48000;
static bool oc_smi;

static void spdif_set_status_rate(uint32_t freq);
static void pwm_out_rate(uint32_t freq);

uint32_t shim_output_clock(void) {
    if (oc_smi) {
        return smi_out_composed();
    }
    uint32_t save = save_and_disable_interrupts();
    uint32_t now = time_us_32();
    {
        uint64_t acc = (uint64_t)(now - oc_last_us) * oc_freq + oc_frac;
        uint32_t frames = (uint32_t)(acc / 1000000u);
        oc_frac = (uint32_t)(acc - (uint64_t)frames * 1000000u);
        oc_frames += frames;
    }
    oc_last_us = now;
    restore_interrupts(save);
    return oc_frames;
}

static void shim_output_clock_set_rate(uint32_t freq) {
    shim_output_clock();    // frames so far count at the old rate
    oc_freq = freq;
    spdif_set_status_rate(freq);
    pwm_out_rate(freq);
    if (oc_smi) {
        smi_out_set_rate(freq);
    }
}

// Accounting as in pico_audio_spdif_multi and pico_audio_i2s_multi, field for field, so DSPi's
// admission, recovery and fill logic runs as on the RP2350. Only the reader differs: an enabled ring
// consumes what the output clock counts from the moment it was enabled. last_read_time_us holds the
// output clock at the last read. READ_AHEAD_ is how far past that clock a composer reads.

// I2S ring frames are as the RP2350 library's, left-justified 32-bit L and R words. S/PDIF ring frames
// are two words that the composer encodes. consumed_words counts two words a frame for both, as there.
#define SHIM_RING_FUNCS(P, T, RING_FRAMES_, ERASE_AHEAD_, READ_AHEAD_)                                    \
    static void P##_shim_stamp_silence(T *inst, uint32_t e, uint32_t n) {                                 \
        P##_stamp_run((uint32_t *)inst->ring, e, NULL, NULL, n);                                          \
    }                                                                                                     \
                                                                                                          \
    /* Brings consumed_frames up to the output clock. Interrupts must be masked. */                      \
    static void P##_shim_advance(T *inst) {                                                               \
        uint32_t clk = shim_output_clock();                                                               \
        uint32_t frames = clk - inst->last_read_time_us;                                                  \
        inst->last_read_time_us = clk;                                                                    \
        if (!inst->enabled || inst->freq == 0) {                                                          \
            return;                                                                                       \
        }                                                                                                 \
        inst->consumed_frames += frames;                                                                  \
        inst->consumed_words += frames * 2u;                                                              \
    }                                                                                                     \
                                                                                                          \
    static void P##_shim_start(T *inst) {                                                                 \
        inst->last_read_time_us = shim_output_clock();                                                    \
        inst->last_read_addr = 0;                                                                         \
        inst->enabled = true;                                                                             \
    }                                                                                                     \
                                                                                                          \
    static void P##_shim_stop(T *inst) {                                                                  \
        P##_shim_advance(inst);                                                                           \
        inst->enabled = false;                                                                            \
    }                                                                                                     \
                                                                                                          \
    uint32_t P##_ring_consumed_words(T *inst) {                                                           \
        uint32_t save = save_and_disable_interrupts();                                                    \
        P##_shim_advance(inst);                                                                           \
        uint32_t out = inst->consumed_words;                                                              \
        restore_interrupts(save);                                                                         \
        return out;                                                                                       \
    }                                                                                                     \
                                                                                                          \
    uint32_t P##_ring_consumed_frames(T *inst) {                                                          \
        uint32_t save = save_and_disable_interrupts();                                                    \
        P##_shim_advance(inst);                                                                           \
        uint32_t out = inst->consumed_frames;                                                             \
        restore_interrupts(save);                                                                         \
        return out;                                                                                       \
    }                                                                                                     \
                                                                                                          \
    uint32_t P##_ring_fill_frames(T *inst) {                                                              \
        return inst->wr_frames - P##_ring_consumed_frames(inst);                                          \
    }                                                                                                     \
                                                                                                          \
    void P##_ring_reset(T *inst) {                                                                        \
        uint32_t save = save_and_disable_interrupts();                                                    \
        inst->wr_frames = 0;                                                                              \
        inst->erased_frames = 0;                                                                          \
        inst->consumed_words = 0;                                                                         \
        inst->consumed_frames = 0;                                                                        \
        inst->consumed_word_rem = 0;                                                                      \
        inst->last_read_addr = 0;                                                                         \
        inst->last_read_time_us = shim_output_clock();                                                    \
        inst->snap_produced_frames = 0;                                                                   \
        inst->snap_consumed_frames = 0;                                                                   \
        inst->recovery_prewrite_fill_frames = UINT32_MAX;                                                 \
        restore_interrupts(save);                                                                         \
        P##_ring_silence_pump(inst, (RING_FRAMES_));                                                      \
    }                                                                                                     \
                                                                                                          \
    void P##_ring_skip(T *inst, uint32_t frames) {                                                        \
        inst->underrun_frames += frames;                                                                  \
        inst->wr_frames += frames;                                                                        \
        uint32_t target = inst->wr_frames + (ERASE_AHEAD_);                                               \
        uint32_t e = inst->erased_frames;                                                                 \
        if ((int32_t)(target - e) > (int32_t)(RING_FRAMES_)) {                                            \
            e = target - (RING_FRAMES_);                                                                  \
        }                                                                                                 \
        if ((int32_t)(target - e) > 0) {                                                                  \
            P##_shim_stamp_silence(inst, e, target - e);                                                  \
            e = target;                                                                                   \
        }                                                                                                 \
        inst->erased_frames = e;                                                                          \
    }                                                                                                     \
                                                                                                          \
    void P##_ring_silence_pump(T *inst, uint32_t max_frames) {                                            \
        uint32_t consumed = P##_ring_consumed_frames(inst);                                               \
        uint32_t target = consumed + (RING_FRAMES_);                                                      \
        uint32_t e = inst->erased_frames;                                                                 \
        if ((int32_t)(e - inst->wr_frames) < 0) {                                                         \
            e = inst->wr_frames;                                                                          \
        }                                                                                                 \
        int32_t need = (int32_t)(target - e);                                                             \
        if (need <= 0) {                                                                                  \
            return;                                                                                       \
        }                                                                                                 \
        uint32_t n = ((uint32_t)need > max_frames) ? max_frames : (uint32_t)need;                         \
        P##_shim_stamp_silence(inst, e, n);                                                               \
        inst->erased_frames = e + n;                                                                      \
    }                                                                                                     \
                                                                                                          \
    /* n frames from l and r, or as silence when l is NULL. */                                            \
    static void P##_shim_write(T *inst, const int32_t *l, const int32_t *r, uint32_t frames) {            \
        uint32_t consumed = P##_ring_consumed_frames(inst);                                               \
        int32_t signed_fill = (int32_t)(inst->wr_frames - consumed);                                      \
        uint32_t fill = (signed_fill > 0) ? (uint32_t)signed_fill : 0u;                                   \
        uint32_t writable_max = (RING_FRAMES_) - (ERASE_AHEAD_);                                          \
        uint32_t writable = (fill < writable_max) ? (writable_max - fill) : 0u;                           \
        if (frames > writable) {                                                                          \
            inst->drop_frames += frames;                                                                  \
            inst->snap_produced_frames = inst->wr_frames;                                                 \
            inst->snap_consumed_frames = consumed;                                                        \
            return;                                                                                       \
        }                                                                                                 \
        uint32_t w = inst->wr_frames;                                                                     \
        P##_stamp_run((uint32_t *)inst->ring, w, l, r, frames);                                           \
        w += frames;                                                                                      \
        inst->wr_frames = w;                                                                              \
        uint32_t e = inst->erased_frames;                                                                 \
        if ((int32_t)(e - w) < 0) {                                                                       \
            e = w;                                                                                        \
        }                                                                                                 \
        uint32_t target = w + (ERASE_AHEAD_);                                                             \
        if ((int32_t)(target - e) > 0) {                                                                  \
            P##_shim_stamp_silence(inst, e, target - e);                                                  \
            e = target;                                                                                   \
        }                                                                                                 \
        inst->erased_frames = e;                                                                          \
        inst->recovery_prewrite_fill_frames = fill > (READ_AHEAD_) ? fill - (READ_AHEAD_) : 0u;           \
        inst->snap_produced_frames = w;                                                                   \
        inst->snap_consumed_frames = consumed;                                                            \
    }                                                                                                     \
                                                                                                          \
    void P##_ring_write_s32(T *inst, const int32_t *l, const int32_t *r, uint32_t frames) {               \
        P##_shim_write(inst, l, r, frames);                                                               \
    }                                                                                                     \
                                                                                                          \
    void P##_ring_write_silence(T *inst, uint32_t frames) {                                               \
        P##_shim_write(inst, NULL, NULL, frames);                                                         \
    }

// S/PDIF rings hold two words a frame, a sample and its status bit each (smi_frame.h), and the composer
// encodes them. What reaches the pin is what pico_audio_spdif_multi's software encoder sends, with the
// channel-status bit taken from the absolute frame index modulo 192 when the frame is written.
#include "smi_frame.h"

static void smi_pins_update(void);    // the SMI composer section below

static uint8_t spdif_channel_status[5] = {0x04, 0x00, 0x00, 0x02, 0x0B};   // byte 3: sample rate
static uint32_t spdif_idle[SMI_SPDIF_BLOCK][2];     // the silent frame at each block phase

static void spdif_set_status_rate(uint32_t freq) {  // channel status byte 3
    switch (freq) {
        case 44100: spdif_channel_status[3] = 0x00; break;
        case 48000: spdif_channel_status[3] = 0x02; break;
        case 96000: spdif_channel_status[3] = 0x0A; break;
        default: spdif_channel_status[3] = 0x01; break;
    }
    smi_spdif_silence_init(spdif_idle, spdif_channel_status);
}

static void audio_spdif_stamp_run(uint32_t *ring, uint32_t w, const int32_t *l, const int32_t *r, uint32_t n) {
    smi_spdif_write(ring, PICO_AUDIO_SPDIF_RING_FRAMES, spdif_idle, w, l, r, n);
}

// I2S words as pico_audio_i2s_multi stores them: the 24-bit sample left-justified, with 0x01 in the pad
// byte so a DAC's zero-detect mute never latches.
#define I2S_PAD_PATTERN 0x01u

// Ring frames w to w + n - 1 from n left and n right samples, or as silence when l is NULL, 4 frames at a time.
static void audio_i2s_stamp_run(uint32_t *ring, uint32_t w, const int32_t *l, const int32_t *r, uint32_t n) {
    const uint32x4_t pad = vdupq_n_u32(I2S_PAD_PATTERN);
    const uint32x4x2_t quiet = {{pad, pad}};
    while (n) {
        uint32_t at = w & (PICO_AUDIO_I2S_RING_FRAMES - 1u);
        uint32_t run = MIN(n, PICO_AUDIO_I2S_RING_FRAMES - at), i = 0;
        uint32_t *f = &ring[at * 2u];
        if (l) {
            for (; i + 4u <= run; i += 4u) {
                uint32x4x2_t v;
                v.val[0] = vorrq_u32(vshlq_n_u32(vreinterpretq_u32_s32(vld1q_s32(&l[i])), 8), pad);
                v.val[1] = vorrq_u32(vshlq_n_u32(vreinterpretq_u32_s32(vld1q_s32(&r[i])), 8), pad);
                vst2q_u32(&f[2u * i], v);
            }
            for (; i < run; i++) {
                f[2u * i] = (uint32_t)l[i] << 8 | I2S_PAD_PATTERN;
                f[2u * i + 1u] = (uint32_t)r[i] << 8 | I2S_PAD_PATTERN;
            }
            l += run;
            r += run;
        } else {
            for (; i + 4u <= run; i += 4u) {
                vst2q_u32(&f[2u * i], quiet);
            }
            for (; i < run; i++) {
                f[2u * i] = f[2u * i + 1u] = I2S_PAD_PATTERN;
            }
        }
        w += run;
        n -= run;
    }
}

SHIM_RING_FUNCS(audio_spdif, audio_spdif_instance_t, PICO_AUDIO_SPDIF_RING_FRAMES, PICO_AUDIO_SPDIF_ERASE_AHEAD, 0u)
SHIM_RING_FUNCS(audio_i2s, audio_i2s_instance_t, PICO_AUDIO_I2S_RING_FRAMES, PICO_AUDIO_I2S_ERASE_AHEAD, 0u)

// ---------------------------------------------------------------------------------------------------
// S/PDIF instances

static audio_spdif_instance_t *spdif_instances[PICO_AUDIO_SPDIF_MAX_INSTANCES];
static uint spdif_instance_count;

static PIO pio_for_index(uint8_t index) {
    return index < NUM_PIOS ? PIO_INSTANCE(index) : pio0;
}

// A slot may run with no pin (AUDIO_SPDIF_PIN_NONE), which keeps its place in time.
static void spdif_claim_pin(const audio_spdif_instance_t *inst) {
    if (inst->pin != AUDIO_SPDIF_PIN_NONE) {
        gpio_set_function(inst->pin, (gpio_function_t)pio_get_funcsel(inst->pio));
    }
}

void audio_spdif_setup(audio_spdif_instance_t *inst, uint32_t sample_freq, const audio_spdif_config_t *config) {
    inst->pio = pio_for_index(config->pio);
    inst->pio_sm = config->pio_sm;
    inst->dma_channel = config->dma_channel;
    inst->dma_reload_channel = config->dma_reload_channel;
    inst->pin = config->pin;
    inst->freq = sample_freq;
    shim_output_clock_set_rate(sample_freq);
    inst->enabled = false;
    inst->instance_index = config->dma_channel;
    inst->ring = (uint32_t *)config->ring_base;
    inst->underrun_frames = 0;
    inst->drop_frames = 0;
    audio_spdif_ring_reset(inst);
    spdif_claim_pin(inst);
    pio_sm_claim(inst->pio, inst->pio_sm);
    dma_channel_claim(inst->dma_channel);
    if (spdif_instance_count < PICO_AUDIO_SPDIF_MAX_INSTANCES) {
        spdif_instances[spdif_instance_count++] = inst;
    }
    smi_pins_update();
}

void audio_spdif_set_enabled(audio_spdif_instance_t *inst, bool enabled) {
    if (enabled == inst->enabled) {
        return;
    }
    uint32_t save = save_and_disable_interrupts();
    if (enabled) {
        audio_spdif_shim_start(inst);
        pio_sm_set_enabled(inst->pio, inst->pio_sm, true);
    } else {
        audio_spdif_shim_stop(inst);
        pio_sm_set_enabled(inst->pio, inst->pio_sm, false);
    }
    restore_interrupts(save);
}

void audio_spdif_attach_pin(audio_spdif_instance_t *inst, uint new_pin) {
    inst->pin = (uint8_t)new_pin;
    spdif_claim_pin(inst);
    smi_pins_update();
}

void audio_spdif_teardown(audio_spdif_instance_t *inst) {
    audio_spdif_set_enabled(inst, false);
    inst->ring = NULL;
    dma_channel_unclaim(inst->dma_channel);
    pio_sm_unclaim(inst->pio, inst->pio_sm);
    uint32_t save = save_and_disable_interrupts();
    for (uint i = 0; i < spdif_instance_count; i++) {
        if (spdif_instances[i] == inst) {
            for (uint j = i; j + 1 < spdif_instance_count; j++) {
                spdif_instances[j] = spdif_instances[j + 1];
            }
            spdif_instance_count--;
            break;
        }
    }
    restore_interrupts(save);
    inst->enabled = false;
    smi_pins_update();
}

uint32_t audio_spdif_enable_sync_prepare(audio_spdif_instance_t *instances[], uint count) {
    uint32_t mask = 0;
    uint32_t save = save_and_disable_interrupts();
    for (uint i = 0; i < count; i++) {
        audio_spdif_shim_start(instances[i]);
        mask |= 1u << instances[i]->pio_sm;
    }
    restore_interrupts(save);
    return mask;
}

void audio_spdif_enable_sync(audio_spdif_instance_t *instances[], uint count) {
    if (count == 0) {
        return;
    }
    uint32_t mask = audio_spdif_enable_sync_prepare(instances, count);
    pio_enable_sm_mask_in_sync(instances[0]->pio, mask);
}

void audio_spdif_apply_pio_frequency(audio_spdif_instance_t *inst, uint32_t sample_freq) {
    uint32_t save = save_and_disable_interrupts();
    audio_spdif_shim_advance(inst);     // frames so far count at the old rate
    inst->freq = sample_freq;
    shim_output_clock_set_rate(sample_freq);
    restore_interrupts(save);
}

void audio_spdif_reset_dma_starvations(void) {
    for (uint i = 0; i < spdif_instance_count; i++) {
        spdif_instances[i]->underrun_frames = 0;
        spdif_instances[i]->drop_frames = 0;
    }
}

uint32_t audio_spdif_get_dma_starvations(void) {
    uint32_t total = 0;
    for (uint i = 0; i < spdif_instance_count; i++) {
        total += spdif_instances[i]->underrun_frames;
    }
    return total;
}

uint32_t audio_spdif_get_dma_starvations_instance(uint index) {
    for (uint i = 0; i < spdif_instance_count; i++) {
        if (spdif_instances[i]->instance_index == index) {
            return spdif_instances[i]->underrun_frames;
        }
    }
    return 0;
}

// ---------------------------------------------------------------------------------------------------
// I2S instances

static audio_i2s_instance_t *i2s_instances[PICO_AUDIO_I2S_MAX_INSTANCES];
static uint i2s_instance_count;


void audio_i2s_setup(audio_i2s_instance_t *inst, uint32_t sample_freq, const audio_i2s_config_t *config) {
    inst->pio = pio_for_index(config->pio);
    inst->pio_sm = config->pio_sm;
    inst->dma_channel = config->dma_channel;
    inst->dma_reload_channel = config->dma_reload_channel;
    inst->data_pin = config->data_pin;
    inst->clock_pin_base = config->clock_pin_base;
    inst->external_clock = config->external_clock;
    inst->clock_master = config->external_clock ? false : config->clock_master;
    inst->freq = sample_freq;
    shim_output_clock_set_rate(sample_freq);
    inst->enabled = false;
    inst->instance_index = config->dma_channel;
    inst->ring = (int32_t *)config->ring_base;
    inst->underrun_frames = 0;
    inst->drop_frames = 0;
    audio_i2s_ring_reset(inst);
    gpio_set_function(config->data_pin, (gpio_function_t)pio_get_funcsel(inst->pio));
    pio_sm_claim(inst->pio, inst->pio_sm);
    dma_channel_claim(inst->dma_channel);
    if (i2s_instance_count < PICO_AUDIO_I2S_MAX_INSTANCES) {
        i2s_instances[i2s_instance_count++] = inst;
    }
    smi_pins_update();
}

void audio_i2s_set_enabled(audio_i2s_instance_t *inst, bool enabled) {
    if (enabled == inst->enabled) {
        return;
    }
    uint32_t save = save_and_disable_interrupts();
    if (enabled) {
        audio_i2s_shim_start(inst);
        pio_sm_set_enabled(inst->pio, inst->pio_sm, true);
    } else {
        audio_i2s_shim_stop(inst);
        pio_sm_set_enabled(inst->pio, inst->pio_sm, false);
    }
    restore_interrupts(save);
}

void audio_i2s_attach_data_pin(audio_i2s_instance_t *inst, uint new_pin) {
    gpio_set_function(new_pin, (gpio_function_t)pio_get_funcsel(inst->pio));
    inst->data_pin = (uint8_t)new_pin;
    smi_pins_update();
}

uint32_t audio_i2s_enable_sync_prepare(audio_i2s_instance_t *instances[], uint count) {
    uint32_t mask = 0;
    uint32_t save = save_and_disable_interrupts();
    for (uint i = 0; i < count; i++) {
        audio_i2s_shim_start(instances[i]);
        mask |= 1u << instances[i]->pio_sm;
    }
    restore_interrupts(save);
    return mask;
}

void audio_i2s_enable_sync(audio_i2s_instance_t *instances[], uint count) {
    if (count == 0) {
        return;
    }
    uint32_t mask = audio_i2s_enable_sync_prepare(instances, count);
    pio_enable_sm_mask_in_sync(instances[0]->pio, mask);
}

void audio_i2s_reset_dma_starvations(void) {
    for (uint i = 0; i < i2s_instance_count; i++) {
        i2s_instances[i]->underrun_frames = 0;
        i2s_instances[i]->drop_frames = 0;
    }
}

uint32_t audio_i2s_get_dma_starvations(void) {
    uint32_t total = 0;
    for (uint i = 0; i < i2s_instance_count; i++) {
        total += i2s_instances[i]->underrun_frames;
    }
    return total;
}

uint32_t audio_i2s_get_dma_starvations_instance(uint index) {
    for (uint i = 0; i < i2s_instance_count; i++) {
        if (i2s_instances[i]->instance_index == index) {
            return i2s_instances[i]->underrun_frames;
        }
    }
    return 0;
}

void audio_i2s_teardown(audio_i2s_instance_t *inst) {
    audio_i2s_set_enabled(inst, false);
    dma_channel_unclaim(inst->dma_channel);
    pio_sm_unclaim(inst->pio, inst->pio_sm);
    uint32_t save = save_and_disable_interrupts();
    for (uint i = 0; i < i2s_instance_count; i++) {
        if (i2s_instances[i] == inst) {
            for (uint j = i; j + 1 < i2s_instance_count; j++) {
                i2s_instances[j] = i2s_instances[j + 1];
            }
            i2s_instance_count--;
            break;
        }
    }
    restore_interrupts(save);
    memset(inst, 0, sizeof(*inst));
    smi_pins_update();
}

void audio_i2s_update_all_frequencies(uint32_t sample_freq) {
    uint32_t save = save_and_disable_interrupts();
    for (uint i = 0; i < i2s_instance_count; i++) {
        audio_i2s_shim_advance(i2s_instances[i]);
        i2s_instances[i]->freq = sample_freq;
    }
    shim_output_clock_set_rate(sample_freq);
    restore_interrupts(save);
}

int8_t audio_i2s_get_clock_master_index(void) {
    for (uint i = 0; i < i2s_instance_count; i++) {
        if (i2s_instances[i]->clock_master) {
            return (int8_t)i2s_instances[i]->instance_index;
        }
    }
    return -1;
}

bool audio_i2s_extclk_framing_slipped(void) {
    return false;
}
void audio_i2s_extclk_stop(void) {}

// ---------------------------------------------------------------------------------------------------
// PWM output slot: pico_audio_pwm_multi's interface on the Pi's PWM block (z4/pwm_audio_pi.c). The block has
// two channels, so there is one slot, on GPIO 12 or 18 with 13 or 19. DSPi refuses a second by itself, as
// every pair is the same slice here. There is no pump: the SMI's composer fills the pulse ring for the
// same frames as its own, so this slot keeps time with the others. One modulator, better than DSPi's Medium
// and close to its High, serves all three quality levels.

#define PWM_SLICE (NUM_PWM_SLICES - 1u)         // one that no pin of hardware/pwm.h has
#define PWM_IDLE (PWM_AUDIO_STEPS / 2u)
#define PWM_PLAYED_FRAMES 80u                   // more than the composer's lead
#define PWM_RING_MASK (PICO_AUDIO_PWM_RING_FRAMES - 1u)

static audio_pwm_instance_t *pwm_inst;
static pwm_audio_mod_t pwm_mod;
static uint32_t pwm_pulses[PWM_AUDIO_RING_FRAMES * PWM_AUDIO_K_MAX * 2u] __attribute__((section(".nocache"), aligned(64)));
static uint32_t pwm_cycles;

static uint32_t pwm_frame_pulses(uint32_t freq) {
    return freq > 50000u ? 4u : 8u;
}

int audio_pwm_pin_pair_slice(uint pin_l, uint pin_r) {
    uint32_t pair = pin_l < 32u && pin_r < 32u ? 1u << pin_l | 1u << pin_r : 0;
    bool ok = (pair & ~0xC3000u) == 0 && (pair & 0x41000u) && (pair & 0x82000u);
    return ok ? (int)PWM_SLICE : -1;
}

bool audio_pwm_rate_params(uint32_t sample_freq, uint32_t *k, uint32_t *top) {
    if (sample_freq != 44100u && sample_freq != 48000u && sample_freq != 96000u) {
        return false;
    }
    *k = pwm_frame_pulses(sample_freq);
    *top = PWM_AUDIO_STEPS;
    return true;
}

// Plain S24 samples, as pico_audio_pwm_multi keeps them. A block that starts behind the composer is late.
static void audio_pwm_stamp_run(uint32_t *ring, uint32_t w, const int32_t *l, const int32_t *r, uint32_t n) {
    audio_pwm_instance_t *inst = pwm_inst;
    if (l && inst && inst->enabled && inst->mode == AUDIO_PWM_MODE_RUN &&
        (int32_t)(w - inst->consumed.frames - PWM_AUDIO_AFTER) < 0) {
        inst->late_writes++;
    }
    for (uint32_t i = 0; i < n; i++) {
        uint32_t *f = &ring[((w + i) & PWM_RING_MASK) * 2u];
        f[0] = l ? (uint32_t)l[i] : 0u;
        f[1] = l ? (uint32_t)r[i] : 0u;
    }
}

#define consumed_frames consumed.frames
#define consumed_words consumed.words
#define consumed_word_rem consumed.rem
SHIM_RING_FUNCS(audio_pwm, audio_pwm_instance_t, PICO_AUDIO_PWM_RING_FRAMES, PICO_AUDIO_PWM_ERASE_AHEAD, PWM_AUDIO_AFTER)
#undef consumed_frames
#undef consumed_words
#undef consumed_word_rem

uint32_t audio_pwm_ring_reader_frames(audio_pwm_instance_t *inst) {
    return audio_pwm_ring_consumed_frames(inst) + inst->reader_lead_frames;
}

// The duty the slot rests at, which ramps move: PWM_IDLE while it plays.
static uint32_t pwm_duty(const audio_pwm_instance_t *inst) {
    return (uint32_t)inst->ramp_acc >> 16;
}

static void pwm_ramp(audio_pwm_instance_t *inst, uint8_t mode, uint32_t target) {
    uint32_t frames = inst->freq / (1000u / AUDIO_PWM_RAMP_MS);
    uint32_t save = save_and_disable_interrupts();
    inst->ramp_step = ((int32_t)(target << 16) - inst->ramp_acc) / (int32_t)frames;
    inst->ramp_left = frames + (target ? 0u : PWM_PLAYED_FRAMES);   // a stop is complete once it has played
    inst->stop_done = false;
    inst->mode = mode;
    restore_interrupts(save);
}

// One frame of a ramp: the duty, and at its end the mode that follows.
static uint32_t pwm_ramp_frame(audio_pwm_instance_t *inst) {
    bool up = inst->mode == AUDIO_PWM_MODE_RAMP_UP;
    int32_t target = up ? (int32_t)(PWM_IDLE << 16) : 0, next = inst->ramp_acc + inst->ramp_step;
    inst->ramp_acc = (up ? next > target : next < target) ? target : next;
    if (--inst->ramp_left == 0) {
        inst->ramp_acc = target;
        inst->mode = up ? AUDIO_PWM_MODE_RUN : AUDIO_PWM_MODE_STOPPED;
        inst->stop_done = !up;
    }
    return pwm_duty(inst);
}

// The pulses of n frames from SMI frame `frame` on, from the DMA interrupt.
void shim_pwm_compose(uint32_t frame, uint32_t n) {
    audio_pwm_instance_t *inst = pwm_inst;
    if (!inst || !inst->freq) {
        return;
    }
    uint32_t c0, c1, k = inst->cfg.k, rf = frame + inst->consumed.frames - inst->last_read_time_us;
    __asm__ volatile("mrc p15, 0, %0, c9, c13, 0" : "=r"(c0));      // PMCCNTR
    while (n) {
        uint32_t at = frame % PWM_AUDIO_RING_FRAMES, run = MIN(MIN(n, PWM_AUDIO_BLOCK), PWM_AUDIO_RING_FRAMES - at);
        uint32_t *out = &pwm_pulses[at * k * 2u];
        bool ramps = inst->enabled && (inst->mode == AUDIO_PWM_MODE_RAMP_UP || inst->mode == AUDIO_PWM_MODE_RAMP_DOWN);
        if (ramps || !inst->enabled || inst->mode != AUDIO_PWM_MODE_RUN) {
            run = ramps ? 1u : run;
            uint32_t duty = ramps ? pwm_ramp_frame(inst) : pwm_duty(inst);
            for (uint32_t i = 0; i < run * k * 2u; i++) {
                out[i] = duty;
            }
        } else {
            float x[2][PWM_AUDIO_BLOCK + PWM_AUDIO_BEFORE + PWM_AUDIO_AFTER + 1u] __attribute__((aligned(16)));
            const float32x4_t top = vdupq_n_f32(PWM_AUDIO_DEPTH * 0.5f), bottom = vnegq_f32(top);
            for (uint32_t i = 0; i < run + PWM_AUDIO_BEFORE + PWM_AUDIO_AFTER; i += 4u) {
                int32_t pair[8];
                const int32_t *from = pair;
                uint32_t f = (rf - PWM_AUDIO_BEFORE + i) & PWM_RING_MASK;
                if (f <= PICO_AUDIO_PWM_RING_FRAMES - 4u) {
                    from = &inst->ring[f * 2u];
                } else {
                    for (uint32_t j = 0; j < 4u; j++) {
                        memcpy(&pair[j * 2u], &inst->ring[((f + j) & PWM_RING_MASK) * 2u], 8);
                    }
                }
                int32x4x2_t v = vld2q_s32(from);
                for (uint32_t c = 0; c < 2u; c++) {
                    float32x4_t y = vmulq_n_f32(vcvtq_f32_s32(c ? v.val[1] : v.val[0]), PWM_AUDIO_DEPTH * 0.5f / 8388608.0f);
                    vst1q_f32(&x[c][i], vmaxq_f32(vminq_f32(y, top), bottom));
                }
            }
            pwm_audio_mod_run(&pwm_mod, (const float *const[2]){x[0], x[1]}, run, k, inst->swap, out);
        }
        frame += run;
        rf += run;
        n -= run;
    }
    __asm__ volatile("mrc p15, 0, %0, c9, c13, 0" : "=r"(c1));
    pwm_cycles += c1 - c0;
}

static bool pwm_configure(audio_pwm_instance_t *inst, uint32_t freq) {
    uint32_t k, top;
    if (!audio_pwm_rate_params(freq, &k, &top)) {
        return false;
    }
    inst->cfg.k = k;
    inst->cfg.top = top;
    inst->freq = freq;
    inst->reader_lead_frames = PWM_AUDIO_AFTER;
    return true;
}

// The outputs' one rate is changing: the pulse ring's layout may too, so the stream stops until DSPi restarts it.
static void pwm_out_rate(uint32_t freq) {
    audio_pwm_instance_t *inst = pwm_inst;
    if (!inst || freq == inst->freq) {
        return;
    }
    pwm_audio_hold(pwm_duty(inst));
    if (pwm_configure(inst, freq)) {
        pwm_audio_pulses(inst->cfg.k);
    } else {
        inst->freq = 0;
    }
}

static void pwm_claim_pins(audio_pwm_instance_t *inst, uint pin_l, uint pin_r) {
    inst->pin_l = (uint8_t)pin_l;
    inst->pin_r = (uint8_t)pin_r;
    inst->swap = pin_l & 1u;
    smi_pins_update();      // the SMI lets go of them
    for (uint32_t i = 0; i < 2u; i++) {
        uint pin = i ? pin_r : pin_l;
        gpio_set_function(pin, GPIO_FUNC_NULL);
        gpio_fn[pin] = GPIO_FUNC_PWM;
        gpio_set_fsel(pin, pwm_block_fsel(pin));
    }
}

static void pwm_free_pins(const audio_pwm_instance_t *inst) {
    for (uint32_t i = 0; i < 2u; i++) {
        uint pin = i ? inst->pin_r : inst->pin_l;
        if (gpio_fn[pin] == GPIO_FUNC_PWM && gpio_fsel(pin) == pwm_block_fsel(pin)) {
            gpio_set_function(pin, GPIO_FUNC_NULL);
        }
    }
}

bool audio_pwm_setup(audio_pwm_instance_t *inst, uint32_t sample_freq, const audio_pwm_config_t *config) {
    if (pwm_inst || !config->ring_base || config->level > PWM_LEVEL_HIGH ||
        audio_pwm_pin_pair_slice(config->pin_l, config->pin_r) < 0 || !pwm_configure(inst, sample_freq)) {
        return false;
    }
    shim_output_clock_set_rate(sample_freq);
    inst->dma_channel = inst->instance_index = config->dma_channel;
    inst->slice = PWM_SLICE;
    inst->level = config->level;
    inst->ring = (int32_t *)config->ring_base;
    inst->enabled = false;
    inst->underrun_frames = inst->drop_frames = inst->late_writes = 0;
    inst->mode = AUDIO_PWM_MODE_STOPPED;
    inst->ramp_acc = 0;
    inst->ramp_left = 0;
    inst->stop_done = true;
    audio_pwm_ring_reset(inst);
    dma_channel_claim(inst->dma_channel);
    uint32_t moved = pwm_pi_lend_block(true);
    for (uint pin = 0; pin < NUM_BANK0_GPIOS; pin++) {
        if (moved >> pin & 1u) {
            gpio_set_fsel(pin, 1u);         // a dimmed pin that had the block, now on the timer
        }
    }
    pwm_audio_open(inst->cfg.k);
    pwm_inst = inst;
    pwm_claim_pins(inst, config->pin_l, config->pin_r);
    return true;
}

// Ramps the pins low from the main loop. Only for a slot that DSPi has not ramped down already.
void audio_pwm_quiesce(audio_pwm_instance_t *inst) {
    audio_pwm_set_enabled(inst, false);
    if (inst != pwm_inst) {
        return;
    }
    for (uint32_t duty = pwm_duty(inst); duty; duty--) {
        pwm_audio_hold(duty - 1u);
        board_delay_us(AUDIO_PWM_RAMP_MS * 1000u / PWM_IDLE);
    }
    pwm_audio_hold(0);
    inst->mode = AUDIO_PWM_MODE_STOPPED;
    inst->ramp_acc = 0;
    inst->ramp_left = 0;
    inst->stop_done = true;
}

void audio_pwm_teardown(audio_pwm_instance_t *inst) {
    if (inst == pwm_inst && inst) {
        audio_pwm_quiesce(inst);
        pwm_free_pins(inst);
        pwm_inst = NULL;
        smi_pins_update();
        pwm_audio_close();
        pwm_pi_lend_block(false);
        dma_channel_unclaim(inst->dma_channel);
    }
    inst->enabled = false;
    inst->ring = NULL;
}

bool audio_pwm_apply_frequency(audio_pwm_instance_t *inst, uint32_t sample_freq) {
    uint32_t k, top;
    if (!audio_pwm_rate_params(sample_freq, &k, &top)) {
        inst->freq = 0;
        if (inst == pwm_inst) {
            pwm_audio_hold(pwm_duty(inst));
        }
        return false;
    }
    shim_output_clock_set_rate(sample_freq);
    return true;
}

bool audio_pwm_attach_pins(audio_pwm_instance_t *inst, uint pin_l, uint pin_r) {
    if (audio_pwm_pin_pair_slice(pin_l, pin_r) < 0) {
        return false;
    }
    audio_pwm_quiesce(inst);
    pwm_free_pins(inst);
    pwm_claim_pins(inst, pin_l, pin_r);
    return true;
}

bool audio_pwm_set_level(audio_pwm_instance_t *inst, pwm_level_t level) {
    if (!inst->freq || level > PWM_LEVEL_HIGH) {
        return false;
    }
    inst->level = (uint8_t)level;
    return true;
}

// The stream starts here, resting, and the slot itself in audio_pwm_enable_sync_start(). A stream that is
// already in step with the SMI plays on, so a restart moves nothing on the pins.
uint32_t audio_pwm_enable_sync_prepare(audio_pwm_instance_t *instances[], uint count) {
    audio_pwm_instance_t *inst = count ? instances[0] : NULL;
    if (!inst || inst != pwm_inst || !inst->freq) {
        return 0;
    }
    audio_pwm_set_enabled(inst, false);
    pwm_audio_mod_reset(&pwm_mod);
    if (!pwm_audio_in_step()) {
        uint32_t duty = pwm_duty(inst);
        for (uint32_t i = 0; i < PWM_AUDIO_RING_FRAMES * inst->cfg.k * 2u; i++) {
            pwm_pulses[i] = duty;
        }
        pwm_audio_start(pwm_pulses, duty);
    }
    if (inst->mode != AUDIO_PWM_MODE_RUN) {
        pwm_ramp(inst, AUDIO_PWM_MODE_RAMP_UP, PWM_IDLE);
    }
    inst->stop_done = false;
    return 1u << PWM_SLICE;
}

void audio_pwm_enable_sync_start(uint32_t slice_mask, io_rw_32 *pio_ctrl, uint32_t pio_bits) {
    if (pio_bits) {
        hw_set_bits(pio_ctrl, pio_bits);
    }
    if (slice_mask && pwm_inst) {
        audio_pwm_shim_start(pwm_inst);
    }
}

void audio_pwm_enable_sync(audio_pwm_instance_t *instances[], uint count) {
    uint32_t mask = audio_pwm_enable_sync_prepare(instances, count);
    uint32_t save = save_and_disable_interrupts();
    audio_pwm_enable_sync_start(mask, NULL, 0);
    restore_interrupts(save);
}

void audio_pwm_set_enabled(audio_pwm_instance_t *inst, bool enabled) {
    if (enabled == inst->enabled) {
        return;
    }
    if (enabled) {
        audio_pwm_enable_sync(&inst, 1);
        return;
    }
    uint32_t save = save_and_disable_interrupts();
    audio_pwm_shim_stop(inst);
    restore_interrupts(save);
}

void audio_pwm_request_stop(audio_pwm_instance_t *inst) {
    if (!inst->enabled) {
        inst->stop_done = inst->mode == AUDIO_PWM_MODE_STOPPED;
    } else if (inst->mode == AUDIO_PWM_MODE_RUN || inst->mode == AUDIO_PWM_MODE_RAMP_UP) {
        pwm_ramp(inst, AUDIO_PWM_MODE_RAMP_DOWN, 0);
    }
}

bool audio_pwm_ramp_down_wait(audio_pwm_instance_t *instances[], uint count, uint32_t timeout_ms) {
    audio_pwm_instance_t *inst = count ? instances[0] : NULL;
    if (!inst || inst != pwm_inst) {
        return true;
    }
    if (!inst->enabled) {
        audio_pwm_quiesce(inst);
        return true;
    }
    audio_pwm_request_stop(inst);
    for (uint32_t t0 = time_us_32(); !inst->stop_done;) {
        if (time_us_32() - t0 > timeout_ms * 1000u) {
            return false;
        }
    }
    return true;
}

// Nothing to run on Core 1, and no flash to stop for.
bool audio_pwm_pump_start(void) {
    return true;
}
void audio_pwm_pump_stop(void) {}
uint32_t audio_pwm_pump_busy_us(void) {
    return 0;
}
void audio_pwm_flash_silence(void) {}
void audio_pwm_flash_resume(void) {}

void audio_pwm_reset_dma_starvations(void) {
    if (pwm_inst) {
        pwm_inst->underrun_frames = pwm_inst->drop_frames = 0;
    }
}
uint32_t audio_pwm_get_dma_starvations(void) {
    return pwm_inst ? pwm_inst->underrun_frames : 0;
}
uint32_t audio_pwm_get_dma_starvations_instance(uint index) {
    return pwm_inst && pwm_inst->instance_index == index ? pwm_inst->underrun_frames : 0;
}
uint32_t audio_pwm_get_late_writes(void) {
    return pwm_inst ? pwm_inst->late_writes : 0;
}
uint32_t audio_pwm_get_late_writes_instance(uint index) {
    return pwm_inst && pwm_inst->instance_index == index ? pwm_inst->late_writes : 0;
}
void audio_pwm_reset_late_writes(void) {
    if (pwm_inst) {
        pwm_inst->late_writes = 0;
    }
}

// ---------------------------------------------------------------------------------------------------
// MCK

// MCK comes from the SMI's clock (smi_out_mck()) on GPIO 4 or 5, whichever DSPi's MCK pin is. The Pi's
// pin rules refuse any other, so a pin smi_out_mck_pin() cannot take leaves MCK where it was.
static uint8_t mck_pin = 0xff;
static bool mck_enabled;
static uint32_t mck_mult = 256;

void audio_i2s_mck_setup(uint pin) {
    mck_pin = (uint8_t)pin;
    smi_out_mck_pin(pin);
}
void audio_i2s_mck_set_enabled(bool enabled) {
    mck_enabled = enabled && mck_pin != 0xff;
    smi_out_mck(mck_enabled ? mck_mult : 0u);
}
void audio_i2s_mck_update_frequency(uint32_t sample_freq, uint32_t multiplier) {
    (void)sample_freq;
    mck_mult = multiplier;
    if (mck_enabled) {
        smi_out_mck(mck_mult);
    }
}
void audio_i2s_mck_change_pin(uint new_pin) {
    mck_pin = (uint8_t)new_pin;
    smi_out_mck_pin(new_pin);
}
uint8_t audio_i2s_mck_get_pin(void) {
    return mck_pin;
}
bool audio_i2s_mck_is_enabled(void) {
    return mck_enabled;
}
void audio_i2s_mck_apply_state(uint pin, bool enabled, uint32_t sample_freq, uint32_t multiplier) {
    if (mck_pin == 0xff) {
        return;
    }
    mck_pin = (uint8_t)pin;
    smi_out_mck_pin(pin);
    audio_i2s_mck_update_frequency(sample_freq, multiplier);
    audio_i2s_mck_set_enabled(enabled);
}

// ---------------------------------------------------------------------------------------------------
// SMI composer: every slot ring onto one parallel stream, 256 words per frame, so all outputs change on
// the same SMI cycle. Each output's pin is an SD line (SD n is GPIO 8 + n), set by smi_pins_update(). An
// S/PDIF cell lasts 2 words and an I2S bit clock 4, at every sample rate.

#define SMI_SLOTS 4u
// One S/PDIF channel-status block, the period of a stream of silence: each ring frame then already holds
// the frame it is next due, and the composer leaves it. The ring is not cached, so the DMA reads what
// the NEON stores wrote with no cache maintenance.
#define SMI_RING_FRAMES 192u

static uint16_t smi_ring[SMI_RING_FRAMES * SMI_FRAME_WORDS] __attribute__((section(".nocache"), aligned(64)));
// What each ring frame was composed from (smi_frame.h).
static uint32_t smi_key[SMI_RING_FRAMES][SMI_FRAME_KEY_WORDS] __attribute__((aligned(64)));
static uint32_t smi_key_adat[SMI_RING_FRAMES][SMI_FRAME_ADAT_WORDS] __attribute__((aligned(32)));

extern uint8_t slot_ring_store[][PICO_AUDIO_SPDIF_RING_BYTES];  // usb_audio.c: one ring per slot

// The ADAT stream (z4/adat_output_pi.c, as DSPi's adat_output.c): DMA channel 13 into pio1 SM 1. The
// composer plays the ring that channel was given from the frame the state machine was enabled, encoding
// each ring frame's samples to one line level per SMI word on SD8 (smi_frame.h), and moves the channel's
// read address on as it composes, as the DMA would.
#define ADAT_DMA_CH 13u
#define ADAT_FRAME_WORDS 8u
static const uint32_t *adat_ring;
static uint32_t adat_ring_frames, adat_start;
static volatile bool adat_on;

// Output pins (GPIO plan, phase 3). The SMI holds the pin of each slot that has an instance, DSPi's BCK
// and LRCLK pins, and the ADAT pin while ADAT is enabled; a pin it no longer needs goes back to an input.
// A layout other than the native one gives the composer a pin map, and its keys a lap of being stale.
extern uint8_t i2s_bck_pin;             // DSPi: the outputs' BCK, LRCLK on the next pin
static smi_pinmap_t smi_map __attribute__((aligned(16)));
static bool smi_map_on;
static uint32_t smi_map_gen, smi_claimed;
static uint8_t smi_adat_pin = 0xFF, smi_bck_seen = 0xFF;

static void shim_adat_enable(bool on) {
    if (on) {
        dma_channel_hw_t *ch = &pico_shim_dma_hw.ch[ADAT_DMA_CH];
        adat_ring = (const uint32_t *)(uintptr_t)ch->read_addr;
        adat_ring_frames = ch->transfer_count / ADAT_FRAME_WORDS;
        adat_start = shim_output_clock();
    }
    adat_on = on && adat_ring && adat_ring_frames;
    // As on the RP2350, a stopped stream holds the pin low until ADAT is disabled, which frees it.
    if (adat_on) {
        smi_adat_pin = adat_output_hw_pin();
    } else if (!adat_output_config_enabled()) {
        smi_adat_pin = 0xFF;
    }
    smi_pins_update();
}

typedef struct {
    const uint32_t *ring;
    uint32_t offset;    // ring frame = SMI frame + offset
    uint8_t bit;
    uint8_t i2s;
} comp_slot_t;

static inline uint32_t smi_slot_of(const void *ring) {
    return (uint32_t)((const uint8_t *)ring - slot_ring_store[0]) / PICO_AUDIO_SPDIF_RING_BYTES;
}

static inline bool smi_line_ok(uint32_t gpio) {
    return gpio >= 8u && gpio <= 23u;
}

static void smi_pins_update(void) {
    uint8_t line[SMI_LINES] = {0, 1, 2, 3, 4, 5, 8};
    uint32_t want = 0, bck = i2s_bck_pin;
    uint32_t save = save_and_disable_interrupts();
    for (uint i = 0; i < spdif_instance_count; i++) {
        audio_spdif_instance_t *inst = spdif_instances[i];
        uint32_t slot = smi_slot_of(inst->ring);
        if (inst->ring && slot < SMI_SLOTS && smi_line_ok(inst->pin)) {
            line[slot] = (uint8_t)(inst->pin - 8u);
            want |= 1u << inst->pin;
        }
    }
    for (uint i = 0; i < i2s_instance_count; i++) {
        audio_i2s_instance_t *inst = i2s_instances[i];
        uint32_t slot = smi_slot_of(inst->ring);
        if (inst->ring && slot < SMI_SLOTS && smi_line_ok(inst->data_pin)) {
            line[slot] = (uint8_t)(inst->data_pin - 8u);
            want |= 1u << inst->data_pin;
        }
    }
    if (smi_line_ok(bck) && smi_line_ok(bck + 1u)) {
        line[SMI_LINE_BCK] = (uint8_t)(bck - 8u);
        line[SMI_LINE_LRCLK] = (uint8_t)(bck - 7u);
        want |= 3u << bck;
    } else {
        want |= 3u << 12;
    }
    if (smi_line_ok(smi_adat_pin)) {
        line[SMI_LINE_ADAT] = (uint8_t)(smi_adat_pin - 8u);
        want |= 1u << smi_adat_pin;
    }
    if (pwm_inst) {
        want &= ~(1u << pwm_inst->pin_l | 1u << pwm_inst->pin_r);
    }
    smi_pinmap_t m;
    bool moved = smi_pinmap_build(&m, line);
    if (moved != smi_map_on || (moved && memcmp(&m, &smi_map, sizeof m) != 0)) {
        smi_map = m;
        smi_map_on = moved;
        smi_map_gen++;
    }
    for (uint32_t g = 8; g <= 23u; g++) {
        if ((want ^ smi_claimed) >> g & 1u) {
            smi_out_pin(g, want >> g & 1u);
        }
    }
    smi_claimed = want;
    smi_bck_seen = (uint8_t)bck;
    restore_interrupts(save);
}

// From the main loop: DSPi can move BCK without rebuilding an instance.
void shim_smi_pins_poll(void) {
    if (i2s_bck_pin != smi_bck_seen) {
        smi_pins_update();
    }
}

static uint32_t smi_gather(comp_slot_t *slots, bool *any_i2s) {
    uint32_t n = 0;
    *any_i2s = false;
    for (uint i = 0; i < spdif_instance_count; i++) {
        audio_spdif_instance_t *inst = spdif_instances[i];
        uint32_t slot = smi_slot_of(inst->ring);
        // A slot with no pin is left out, as its line may be another output's.
        if (inst->enabled && inst->ring && slot < SMI_SLOTS && smi_line_ok(inst->pin)) {
            slots[n++] = (comp_slot_t){(const uint32_t *)inst->ring, inst->consumed_frames - inst->last_read_time_us,
                                       (uint8_t)slot, 0};
        }
    }
    for (uint i = 0; i < i2s_instance_count; i++) {
        audio_i2s_instance_t *inst = i2s_instances[i];
        uint32_t slot = smi_slot_of(inst->ring);
        if (inst->enabled && inst->ring && slot < SMI_SLOTS) {
            slots[n++] = (comp_slot_t){(const uint32_t *)inst->ring, inst->consumed_frames - inst->last_read_time_us,
                                       (uint8_t)slot, 1};
            *any_i2s = true;
        }
    }
    return n;
}

// Hands smi_frames_a32 runs of frames in which no slot's ring wraps. A ring frame whose key shows the
// same words is left as it is, which is every frame while the outputs are silent. After a change of
// slot types, or a gap in what was composed, the keys are not trusted for one lap of the ring.
static uint32_t smi_compose(uint32_t frame, uint16_t *dst, uint32_t ring_idx, uint32_t n) {
    static const uint32_t zeros[4];
    static uint32_t last_cfg, last_gen, next_idx, stale_frames;
    comp_slot_t found[2u * SMI_SLOTS];
    bool any_i2s;
    uint32_t nf = smi_gather(found, &any_i2s);
    // BCK and LRCLK also run for the I2S input: as its clock master, or to be locked to an external one.
    any_i2s |= i2s_input_is_clock_master() || i2s_input_pi_owns_pll();
    const uint32_t *ring[SMI_SLOTS];
    uint32_t offset[SMI_SLOTS], wrap[SMI_SLOTS][4];
    bool adat = adat_on;
    smi_frame_job_t job = {.raw = {zeros, zeros, zeros, zeros}, .clocks = any_i2s, .map = smi_map_on ? &smi_map : NULL};
    uint32_t cfg = 1u << 31 | (uint32_t)adat << 9 | (uint32_t)any_i2s << 8;
    for (uint32_t s = 0; s < nf; s++) {
        uint32_t slot = found[s].bit;
        ring[slot] = found[s].ring;
        offset[slot] = found[s].offset;
        job.type[slot] = found[s].i2s ? SMI_SLOT_I2S : SMI_SLOT_SPDIF;
        job.stride[slot] = found[s].i2s ? 8u : SMI_SPDIF_STRIDE;
        cfg |= job.type[slot] << (2u * slot);
    }
    if (cfg != last_cfg || smi_map_gen != last_gen || ring_idx != next_idx) {
        stale_frames = SMI_RING_FRAMES;
    }
    last_cfg = cfg;
    last_gen = smi_map_gen;
    next_idx = ring_idx + n == SMI_RING_FRAMES ? 0 : ring_idx + n;
    job.stale = stale_frames;
    stale_frames -= n < stale_frames ? n : stale_frames;

    uint32_t wrote = 0;
    while (n) {
        uint32_t run = n;
        for (uint32_t s = 0; s < SMI_SLOTS; s++) {
            if (job.type[s] == SMI_SLOT_SPDIF) {
                // The frame and, for the key, the one after, which wraps at the ring's end.
                uint32_t rf = (frame + offset[s]) & (PICO_AUDIO_SPDIF_RING_FRAMES - 1u);
                job.raw[s] = &ring[s][rf * 2u];
                if (rf == PICO_AUDIO_SPDIF_RING_FRAMES - 1u) {
                    wrap[s][0] = ring[s][rf * 2u];
                    wrap[s][1] = ring[s][rf * 2u + 1u];
                    wrap[s][2] = ring[s][0];
                    wrap[s][3] = ring[s][1];
                    job.raw[s] = wrap[s];
                    run = 1;
                } else {
                    run = MIN(run, PICO_AUDIO_SPDIF_RING_FRAMES - 1u - rf);
                }
            } else if (job.type[s] == SMI_SLOT_I2S) {
                // The frame before and this one, which wrap at the ring's start.
                uint32_t at = ((frame + offset[s]) * 2u - 2u) & (PICO_AUDIO_I2S_RING_FRAMES * 2u - 1u);
                job.raw[s] = &ring[s][at];
                if (at > PICO_AUDIO_I2S_RING_FRAMES * 2u - 4u) {
                    for (uint32_t j = 0; j < 4u; j++) {
                        wrap[s][j] = ring[s][(at + j) & (PICO_AUDIO_I2S_RING_FRAMES * 2u - 1u)];
                    }
                    job.raw[s] = wrap[s];
                    run = 1;
                } else {
                    run = MIN(run, (PICO_AUDIO_I2S_RING_FRAMES * 2u - 2u - at) / 2u);
                }
            }
        }
        if (adat) {
            uint32_t af = (frame - adat_start) % adat_ring_frames;
            job.adat = &adat_ring[af * ADAT_FRAME_WORDS];
            job.adat_key = smi_key_adat[ring_idx];
            run = MIN(run, adat_ring_frames - af);
        }
        wrote += smi_frames_a32(dst, &job, smi_key[ring_idx], run);
        frame += run;
        ring_idx += run;
        dst += run * SMI_FRAME_WORDS;
        n -= run;
    }
    if (adat) {
        pico_shim_dma_hw.ch[ADAT_DMA_CH].read_addr =
            (uint32_t)(uintptr_t)&adat_ring[((frame - adat_start) % adat_ring_frames) * ADAT_FRAME_WORDS];
    }
    return wrote;
}

static uint32_t outputs_compose(uint32_t frame, uint16_t *dst, uint32_t ring_idx, uint32_t n) {
    shim_pwm_compose(frame, n);
    return smi_compose(frame, dst, ring_idx, n);
}

// Starts the SMI stream (before DSPi creates its slots), and from then on the output clock is its frame count.
void shim_smi_start(void) {
    smi_spdif_silence_init(spdif_idle, spdif_channel_status);
    if (smi_out_start(smi_ring, SMI_RING_FRAMES, oc_freq, 0, outputs_compose)) {
        oc_smi = true;
    }
    smi_pins_update();
}

// Bench: the PWM slot. With `mark`, one frame that is composed and not yet sent goes low on every output, so
// that the PWM pins can be timed against the SMI's.
void shim_pwm_status(pwm_out_status_t *out, bool mark) {
    const audio_pwm_instance_t *inst = pwm_inst;
    pwm_audio_status(&out->hw);
    out->running = inst ? 1u | (uint32_t)inst->enabled << 1 | (uint32_t)pwm_audio_in_step() << 2 | (uint32_t)inst->mode << 8 : 0;
    out->pins = inst ? inst->pin_l | (uint32_t)inst->pin_r << 8 : 0xFFFFu;
    out->pulses = inst ? inst->cfg.k : 0;
    out->underruns = inst ? inst->underrun_frames : 0;
    out->late = inst ? inst->late_writes : 0;
    out->cycles = pwm_cycles;
    if (mark && inst) {
        uint32_t frame = smi_out_frames() + 30u;
        memset(&smi_ring[smi_out_ring_index(frame) * SMI_FRAME_WORDS], 0, SMI_FRAME_WORDS * 2u);
        memset(smi_key[smi_out_ring_index(frame)], 0xFF, sizeof(smi_key[0]));
        uint32_t *p = &pwm_pulses[frame % PWM_AUDIO_RING_FRAMES * inst->cfg.k * 2u];
        for (uint32_t i = 0; i < inst->cfg.k * 2u; i++) {
            p[i] = 0;
        }
    }
}

// Bench: copies n frames that are composed but not yet sent, and returns the first one's frame number.
// Interrupts stay on (the ring is slow to read), so a copy the composer caught up with is taken again.
uint32_t shim_smi_snapshot(uint16_t *out, uint32_t n) {
    uint32_t first = 0;
    for (uint32_t tries = 0; tries < 4u; tries++) {
        first = smi_out_frames() + 4u;     // composed (the composer is ahead) and not yet sent
        uint32_t idx = smi_out_ring_index(first);
        for (uint32_t k = 0; k < n; k++, idx = idx + 1u == SMI_RING_FRAMES ? 0 : idx + 1u) {
            memcpy(&out[k * SMI_FRAME_WORDS], &smi_ring[idx * SMI_FRAME_WORDS], SMI_FRAME_WORDS * 2u);
        }
        if (smi_out_composed() - first < SMI_RING_FRAMES) {
            break;
        }
    }
    return first;
}
