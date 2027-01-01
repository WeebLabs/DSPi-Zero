// Boots the whole pizero_z4 image under QEMU's raspi3b and drives it from inside: a sine arrives as the
// host's USB audio and DSPi's vendor commands are dispatched as the host would send them, while the real
// main loop runs. It covers start-up, stream starts, rate changes, output and input switches and presets.
// QEMU has no USB device controller, SMI or paced DMA, so those are wrapped out (run_qemu_boot.sh), and the
// output rings drain against the system timer (pico_shim.c). It prints PASS or the checks that failed.

#include <math.h>
#include <stdarg.h>
#include <stdio.h>
#include <string.h>

#include "board.h"
#include "uart.h"
#include "tusb.h"

#include "config.h"
#include "audio_input.h"
#include "audio_pipeline.h"
#include "output_latency.h"
#include "siggen.h"
#include "z4/cpu_meter.h"
#include "z4/spdif_rx_pi.h"
#include "z4/card_store.h"
#include "z4/i2c_pi.h"
#include "z4/pwm_pi.h"
#include "z4/uart_ctrl_pi.h"
#include "z4/pwm_audio_mod.h"
#include "z4/z4.h"
#include "control_surfaces.h"
#include "crc32.h"
#include "save_policy.h"
#include "usb_audio.h"
#include "vc_core.h"
#include "vc_ctrl.h"
#include "bulk_params.h"
#include "usb_descriptors.h"
#include "../z4/pcm_capture_pi.h"
#include "../z4/z4_globals.h"

// ---------------------------------------------------------------------------------------------------
// What QEMU cannot run

void __wrap_shim_smi_start(void) {}
bool __wrap_tusb_rhport_init(uint8_t rhport, const tusb_rhport_init_t *init) {
    (void)rhport, (void)init;
    return true;
}
void __wrap_pcm_capture_start(pcm_capture_fn fn) {
    (void)fn;
}
void __wrap_i2s_input_pi_enable(void) {}

// The PWM slot's stream: QEMU would run its endless DMA at once. The SMI's composer does not run either, so
// its part of the slot runs here, up to the output clock, and the pulses' average is the sound on the pins.
static const uint32_t *pulse_ring;
static uint32_t pulse_starts;
static float pulse_peak[2];         // of GPIO 12 or 18, and 13 or 19
void __wrap_pwm_audio_start(const uint32_t *ring, uint32_t duty) {
    (void)duty;
    pulse_ring = ring;
    pulse_starts++;
}
static void pulses_poll(void) {
    static uint32_t done;
    pwm_out_status_t s;
    shim_pwm_status(&s, false);
    for (uint32_t now = shim_output_clock(); done != now;) {
        uint32_t n = now - done < 32u ? now - done : 32u;
        shim_pwm_compose(done, n);
        for (uint32_t f = done; pulse_ring && s.pulses && f != done + n; f++) {
            for (uint32_t c = 0; c < 2; c++) {
                uint32_t sum = 0;
                for (uint32_t k = 0; k < s.pulses; k++) {
                    sum += pulse_ring[(f % PWM_AUDIO_RING_FRAMES * s.pulses + k) * 2u + c];
                }
                float v = fabsf((float)sum / (float)s.pulses / (PWM_AUDIO_STEPS / 2u) - 1.0f) / PWM_AUDIO_DEPTH;
                pulse_peak[c] = v > pulse_peak[c] && s.running >> 8 == 1u ? v : pulse_peak[c];
            }
        }
        done += n;
    }
}

// The card, which the test can have refuse its writes.
static bool card_refuses;
static uint32_t muted_passes;       // passes of the main loop with DSPi's outputs muted
bool __real_sd_write_begin(uint32_t lba, const void *buf, uint32_t blocks, uint32_t stride);
bool __wrap_sd_write_begin(uint32_t lba, const void *buf, uint32_t blocks, uint32_t stride) {
    return !card_refuses && __real_sd_write_begin(lba, buf, blocks, stride);
}

// ---------------------------------------------------------------------------------------------------
// The host's audio: 16-bit stereo at the clock's rate, a 1 kHz sine at half scale on the left and a
// quarter on the right

static bool streaming;
static uint32_t host_rate = 48000, stream_us, sent;
static float phase;

// Stands in for the USB feedback, which needs the controller's SOFs and the SMI: every millisecond the host
// sends up to half a frame more or less, to bring slot 1's ring to DSPi's target. DSPi leaves that to the
// feedback after an output switch, which restarts the ring nearly empty.
static uint32_t follow_feedback(void) {
    static uint32_t last_ms;
    static int32_t halves;
    uint32_t ms = (board_micros() - stream_us) / 1000u;
    if (ms < last_ms) {
        halves = 0;
    } else if (ms != last_ms && ms > 100u) {
        int32_t err = (int32_t)output_ring_target_frames - output_ring_fill_signed(0);
        halves += err > 24 ? 1 : err < -24 ? -1 : 0;
    }
    last_ms = ms;
    return (uint32_t)(halves / 2);
}

uint16_t __wrap_tud_audio_n_available(uint8_t func_id) {
    (void)func_id;
    if (!streaming) {
        return 0;
    }
    uint32_t due = (uint32_t)((uint64_t)(board_micros() - stream_us) * host_rate / 1000000u) + follow_feedback() - sent;
    if ((int32_t)due < 0) {
        due = 0;
    }
    if (due > 2000u) {
        sent += due - 2000u;    // a full FIFO drops the rest
        due = 2000u;
    }
    return (uint16_t)(due * 4u);
}

uint16_t __wrap_tud_audio_n_read(uint8_t func_id, void *buffer, uint16_t bufsize) {
    (void)func_id;
    uint32_t n = __wrap_tud_audio_n_available(0) / 4u;
    n = n < bufsize / 4u ? n : bufsize / 4u;
    int16_t *p = buffer;
    for (uint32_t i = 0; i < n; i++) {
        float s = sinf(phase);
        phase += 6.2831853f * 1000.0f / (float)host_rate;
        if (phase > 6.2831853f) {
            phase -= 6.2831853f;
        }
        p[2 * i] = (int16_t)(16384.0f * s);
        p[2 * i + 1] = (int16_t)(8192.0f * s);
    }
    sent += n;
    return (uint16_t)(n * 4u);
}

static void set_alt(uint8_t alt) {
    tusb_control_request_t r = {.wIndex = ITF_NUM_AUDIO_STREAMING, .wValue = alt};
    stream_us = board_micros();
    sent = 0;
    streaming = alt != 0;
    tud_audio_set_itf_cb(0, &r);
}

static void set_rate(uint32_t hz) {
    audio_control_request_t r = {.bEntityID = UAC2_ENTITY_CLOCK, .bControlSelector = AUDIO_CS_CTRL_SAM_FREQ,
                                 .bRequest = AUDIO_CS_REQ_CUR, .wLength = 4};
    audio_control_cur_4_t v = {.bCur = (int32_t)hz};
    tud_audio_set_req_entity_cb(0, (tusb_control_request_t const *)&r, (uint8_t *)&v);
    host_rate = hz;
}

// ---------------------------------------------------------------------------------------------------

static uint32_t checks, failures;

static void check(bool ok, const char *fmt, ...) {
    char line[128];
    va_list ap;
    va_start(ap, fmt);
    vsnprintf(line, sizeof(line), fmt, ap);
    va_end(ap);
    checks++;
    failures += !ok;
    printf("%s %s\n", ok ? "  ok  " : " FAIL ", line);
}

static void set(uint16_t id, uint16_t addr, const void *data, uint16_t len) {
    VcResult r = vc_set(CTRL_SOURCE_USB, id, addr, data, len);
    check(r == VC_OK, "set %04x[%x]: result %d", id, addr, (int)r);
}
static void set8(uint16_t id, uint16_t addr, uint8_t v) {
    set(id, addr, &v, 1);
}
// A change DSPi must refuse, with its reason.
static void refuse8(uint16_t id, uint16_t addr, uint8_t v, VcResult want) {
    VcResult r = vc_set(CTRL_SOURCE_USB, id, addr, &v, 1);
    check(r == want, "set %04x[%x] = %u refused: result %d", id, addr, v, (int)r);
}
static void setf(uint16_t id, uint16_t addr, float v) {
    set(id, addr, &v, 4);
}
static uint32_t get(uint16_t id, uint16_t addr) {
    const uint8_t *out;
    uint16_t len;
    uint32_t v = 0;
    VcResult r = vc_get(CTRL_SOURCE_USB, id, addr, &out, &len);
    if (r != VC_OK) {
        check(false, "get %04x[%x]: result %d", id, addr, (int)r);
        return 0xDEADBEEFu;
    }
    memcpy(&v, out, len < 4 ? len : 4);
    return v;
}

// The CPU meter's last half second, as tools/cpu_check.py shows it. The counts mean something only with
// QEMU_ARGS="-icount shift=0", where an instruction takes one cycle.
static void print_meter(const char *what) {
    cpu_meter_status_t m;
    cpu_meter_status(&m);
    for (uint32_t r = 0; r < CPU_METER_REGIONS; r++) {
        printf("meter, %s, %s: %u calls, %u cycles each, longest %u, counted as work %u.%02u%%\n", what,
               r == CPU_METER_PRODUCER ? "producer" : "services", (unsigned)m.calls[r],
               (unsigned)((m.work_cycles[r] + m.idle_cycles[r]) / (m.calls[r] ? m.calls[r] : 1u)),
               (unsigned)m.max_cycles[r], (unsigned)(m.work_cycles[r] / (m.window_cycles / 100u + 1u)),
               (unsigned)((uint64_t)m.work_cycles[r] * 10000u / (m.window_cycles + 1u) % 100u));
    }
}

// The last 150 ms before each step: DSPi's peaks are per block, and the emulator's pauses empty a ring now
// and then, so a level is the highest seen and a fill is right if it mostly was.
static uint32_t peak_max[2], passes, good_fills;

static void observe(bool restart) {
    if (restart) {
        peak_max[0] = peak_max[1] = passes = good_fills = 0;
        pulse_peak[0] = pulse_peak[1] = 0;
    }
    for (uint32_t o = 0; o < 2; o++) {
        uint32_t p = global_status.peaks[NUM_INPUT_CHANNELS + o];
        peak_max[o] = p > peak_max[o] ? p : peak_max[o];
    }
    int32_t fill = output_ring_fill_signed(0);
    passes++;
    good_fills += fill > 0 && fill < 1024;
}

static uint32_t out_peak(uint32_t out) {
    return peak_max[out];
}

static uint32_t packets;
static uint32_t since(uint32_t *last) {
    uint32_t now = (uint32_t)total_samples_produced, d = now - *last;
    *last = now;
    return d;
}

// Audio flows at `rate`, out of outputs 1 and 2 at the levels sent, with slot 1's ring near its target.
static void check_audio(const char *what, uint32_t rate) {
    check(audio_state.freq == rate, "%s: pipeline at %u Hz", what, (unsigned)audio_state.freq);
    check(sync_started && !preset_loading, "%s: streaming, not muted", what);
    uint32_t l = out_peak(0), r = out_peak(1);
    check(l > 14000 && l < 19000 && r > 7000 && r < 9500, "%s: output peaks %u %u", what, (unsigned)l, (unsigned)r);
    check(good_fills > passes / 2u, "%s: slot 1's ring in range on %u of %u passes, %d frames now", what,
          (unsigned)good_fills, (unsigned)passes, (int)output_ring_fill_signed(0));
}

// run_qemu_boot.sh sets this where QEMU counts instructions for time. Without, a pin's edges wait for the Mac.
#define EXACT_TIME (*(volatile uint32_t *)0x01F00020u == 1u)
static bool near_level(uint32_t a, uint32_t b) {
    // A frame's few pulses are rounded to whole steps, and a block the emulator lost makes the curve overshoot.
    uint32_t off = EXACT_TIME ? 7u : 15u;
    return a * 100u > b * (100u - off) && a * 100u < b * (100u + off);
}
// The PWM slot plays what the pipeline put out, with `left` on the first (0) or second pin of each channel pair.
static void check_slot1(const char *what, uint32_t rate) {
    check(audio_state.freq == rate && sync_started && !preset_loading && out_peak(0) > 1000, "%s: playing at %u Hz", what,
          (unsigned)audio_state.freq);
    check(good_fills > passes / 2u, "%s: slot 1's ring in range on %u of %u passes, %d frames now", what,
          (unsigned)good_fills, (unsigned)passes, (int)output_ring_fill_signed(0));
}
static void check_pwm(const char *what, uint32_t rate, uint32_t pulses, uint32_t left) {
    pwm_out_status_t s;
    check_slot1(what, rate);
    shim_pwm_status(&s, false);
    uint32_t l = (uint32_t)(pulse_peak[left] * 32767.0f), r = (uint32_t)(pulse_peak[!left] * 32767.0f);
    check((s.running & 3u) == 3u && s.running >> 8 == 1u && s.pulses == pulses, "%s: playing, %u pulses a frame: %x", what,
          (unsigned)s.pulses, (unsigned)s.running);
    check(near_level(l, out_peak(0)) && near_level(r, out_peak(1)), "%s: on the pins %u %u, from the pipeline %u %u", what,
          (unsigned)l, (unsigned)r, (unsigned)out_peak(0), (unsigned)out_peak(1));
}
static uint8_t pwm_old_pin[2];
static uint32_t pin_function(uint32_t gpio) {
    return *(volatile uint32_t *)(0x3F200000u + 4u * (gpio / 10u)) >> 3u * (gpio % 10u) & 7u;
}

static uint32_t step, wait_until_ms;
static const struct { uint8_t a; } zero;

// DSPi's crc32.c, which z4/crc32_pi.c replaces.
static uint32_t crc32_plain(uint32_t crc, const uint8_t *p, size_t len) {
    crc = ~crc;
    while (len--) {
        crc ^= *p++;
        for (int k = 0; k < 8; k++) {
            crc = (crc >> 1) ^ (0xEDB88320u & (0u - (crc & 1u)));
        }
    }
    return ~crc;
}

static void check_crc32(void) {
    static uint8_t data[300];
    uint32_t wrong = 0;
    for (uint32_t i = 0; i < sizeof(data); i++) {
        data[i] = (uint8_t)(i * 167u + (i >> 3));
    }
    for (uint32_t from = 0; from < 8; from++) {
        for (uint32_t len = 0; len < 280; len++) {
            wrong += crc32_update(len * 77u, data + from, len) != crc32_plain(len * 77u, data + from, len);
        }
    }
    check(wrong == 0 && crc32_update(0, "123456789", 9) == 0xCBF43926u, "CRC-32 as DSPi's: %u wrong", (unsigned)wrong);
}

// What the first start on a fresh card leaves for the second (run_qemu_boot.sh starts the image twice on
// one card): a preset with its name, a moved pin, an output type and the slots in use, and a master volume.
#define KEPT_NAME "Kept over a restart"

static uint32_t slot_underruns(void) {
    return spdif_instance_ptrs[0]->underrun_frames;
}

static card_store_status_t card(void) {
    card_store_status_t c;
    card_store_status(&c);
    return c;
}

static bool second_start(void) {
    const uint8_t *out;
    uint16_t len;
    return vc_get(CTRL_SOURCE_USB, VC_STORE_PRESET_NAME, 4, &out, &len) == VC_OK &&
           !strncmp((const char *)out, KEPT_NAME, len);
}

// A new kernel.img, as tools/pizero_load.py --install sends it. The image's own start, so the first
// instruction is right, then a pattern.
static void send_kernel(uint32_t size, bool spoil) {
    extern const uint32_t _start[];
    static uint8_t data[4096];
    uint32_t crc = 0;
    for (uint32_t pass = 0; pass < 2; pass++) {
        for (uint32_t at = 0; at < size; at += sizeof(data)) {
            uint32_t n = size - at < sizeof(data) ? size - at : sizeof(data);
            for (uint32_t i = 0; i < n; i++) {
                data[i] = (uint8_t)((at + i) * 7u + (at >> 12));
            }
            if (at == 0) {
                memcpy(data, _start, 4);
            }
            if (pass == 0) {
                crc = crc32_update(crc, data, n);
            } else {
                uint8_t *to = card_install_buffer(at, n);
                check(to != NULL, "kernel bytes at %u taken", (unsigned)at);
                if (to) {
                    memcpy(to, data, n);
                    card_install_received(n);
                }
            }
        }
        if (pass == 0) {
            check(card_install_begin(size, crc ^ (spoil ? 1u : 0u)), "a kernel of %u bytes begun", (unsigned)size);
        }
    }
    check(card_install_commit(), "kernel handed over");
}

// Control surfaces. QEMU has no pulls, but GPSET and GPCLR move an input's level, as a switch would.
static void pin_level(uint32_t gpio, bool high) {
    *(volatile uint32_t *)(high ? 0x3F20001Cu : 0x3F200028u) = 1u << gpio;
}
static bool pin_high(uint32_t gpio) {
    return *(volatile uint32_t *)0x3F200034u >> gpio & 1u;
}
static void bind_slot(uint8_t slot, CsBinding b) {
    set(VC_CS_BINDING, slot, &b, sizeof(b));
}
static uint32_t slot_result(uint8_t slot) {
    const uint8_t *out;
    uint16_t len;
    if (vc_get(CTRL_SOURCE_USB, VC_CS_STATUS, 0, &out, &len) != VC_OK) {
        return 0xFFu;
    }
    const CsStatusPacket *p = (const void *)out;
    return p->slot_status[slot] ? p->slot_status[slot] : p->active_mask >> slot & 1u ? 0 : 0xFEu;     // not live
}
// How much of 40 ms a pin is high, in tenths of a percent.
static uint32_t pin_duty(uint32_t gpio) {
    uint32_t high = 0, all = 0, t0 = board_micros();
    while (board_micros() - t0 < 40000u) {
        high += pin_high(gpio);
        all++;
    }
    return high * 1000u / all;
}
static bool near(uint32_t v, uint32_t want) {
    if (!EXACT_TIME) {
        return v > 5u;
    }
    return v + 20u >= want && v <= want + 20u;
}
static CsBinding dimmed(uint8_t gpio, uint8_t flags, int16_t percent) {
    return (CsBinding){.type = CS_TYPE_AUX_PWM, .gpio = {gpio, CS_GPIO_UNUSED}, .flags = flags,
                       .extras = CS_AUX_X_BOOT_ON | CS_AUX_X_LINEAR, .value = (int16_t)(percent * 256)};
}
// A request to DSPi's UART interface (uart_control.h), and its reply, with the UART looped back. The log is off
// meanwhile, so the results wait here.
static uint16_t crc16(const uint8_t *p, uint32_t n) {
    uint16_t c = 0xFFFF;
    while (n--) {
        c ^= (uint16_t)(*p++ << 8);
        for (int i = 0; i < 8; i++) {
            c = (uint16_t)(c & 0x8000u ? c << 1 ^ 0x1021 : c << 1);
        }
    }
    return c;
}
static void uart_ask(uint8_t type, uint16_t id, const uint8_t *data, uint16_t len, uint16_t spoil) {
    uint8_t *f = uart_bench_out;
    uint32_t n = 9;
    f[0] = 0xA5;
    f[1] = type;
    f[2] = (uint8_t)id;
    f[3] = f[4] = f[5] = 0;
    f[6] = (uint8_t)(id >> 8);
    f[7] = (uint8_t)len;
    f[8] = (uint8_t)(len >> 8);
    for (uint32_t i = 0; data && i < len; i++) {
        f[n++] = data[i];
    }
    uint16_t c = (uint16_t)(crc16(f + 1, n - 1) ^ spoil);
    f[n++] = (uint8_t)c;
    f[n++] = (uint8_t)(c >> 8);
    uart_bench_send(n, false);
}
typedef struct {
    uint32_t type, status, len, first;
    bool whole;
} uart_reply_t;
static uart_reply_t uart_replies[6];
static uart_reply_t uart_reply(void) {
    uart_bench_status_t s;
    uart_bench_status(&s);
    const uint8_t *f = uart_bench_in;
    uart_reply_t r = {f[1], f[2], f[3] | (uint32_t)f[4] << 8, f[5], false};
    r.whole = s.taken == r.len + 7u && !s.unsent && !s.errors && f[0] == 0xA5 &&
              crc16(f + 1, r.len + 4u) == (f[r.len + 5u] | f[r.len + 6u] << 8);
    return r;
}
static float master_db(void) {
    uint32_t v = get(VC_ROUTE_MASTER_VOLUME, 0);
    float db;
    memcpy(&db, &v, 4);
    return db;
}

static uint32_t second_run(uint32_t n) {
    switch (n) {
    case 0: {
        card_store_status_t c = card();
        printf("second start: card state %u, loaded in %u us\n", (unsigned)c.state, (unsigned)c.load_us);
        check(c.state == CARD_STORE_READY && !c.created, "the settings file was there");
        check(get(VC_STORE_PRESET_ACTIVE, 0) == 4, "preset 5 is active again");
        check(get(VC_OUTPUT_PIN, 1) == 17, "slot 2 is still on GPIO 17, is %u", (unsigned)get(VC_OUTPUT_PIN, 1));
        check(get(VC_OUTPUT_TYPE, 2) == OUTPUT_TYPE_I2S, "slot 3 is still I2S");
        check(get(VC_CLOCK_I2S_BCK_PIN, 0) == 18, "BCK is still on GPIO 18");
        check(get(VC_OUTPUT_SLOT_COUNT, 0) == 4, "four slots still in use");
        uint32_t g = get(VC_ROUTE_OUTPUT_GAIN, 0);
        float db;
        memcpy(&db, &g, 4);
        check(db < -2.9f && db > -3.1f, "the preset's -3 dB is back");
        check((get(VC_CS_BINDING, 1) & 0xFFu) == CS_TYPE_LED && slot_result(1) == 0, "the LED binding is back");
        setf(VC_ROUTE_MASTER_VOLUME, 0, 0.0f);
        set_alt(1);
        return 600;
    }
    case 1: {
        check(out_peak(0) > 10000 && out_peak(0) < 13500, "the preset sounds: peak %u", (unsigned)out_peak(0));
        set_alt(0);
        check(card_store_sync(), "nothing left to write");
        printf("%s: %u checks, %u failed\n", failures ? "FAILED" : "PASS", (unsigned)checks, (unsigned)failures);
        return 0;
    }
    default:
        return 1000;
    }
}

static uint32_t run_step(uint32_t n) {
    static bool second, no_card;
    static uint32_t before_mutes, before_saves, before_underruns;
    if (no_card && n == 26) {
        n = step = 31;      // the card's own steps
    }
    if (n == 0) {
        second = second_start();
    }
    if (second) {
        return second_run(n);
    }
    switch (n) {
    case 0:
        check_crc32();
        {
            card_store_status_t c = card();
            printf("card: state %u, FatFs %u, SD error %u status %08x, %u blocks, %u Hz, start %u us, load %u us\n",
                   (unsigned)c.state, (unsigned)c.fat_result, (unsigned)c.sd.error, (unsigned)c.sd.status,
                   (unsigned)c.sd.blocks, (unsigned)c.sd.clock_hz, (unsigned)c.sd.init_us, (unsigned)c.load_us);
            no_card = c.state == CARD_STORE_NONE;
            if (no_card) {
                printf("no usable card: settings are in RAM only\n");
            } else {
                check(c.created, "a settings file was made on the card");
            }
        }
        check(get(VC_SYS_PLATFORM, 0) != 0xDEADBEEFu, "DSPi answers");
        printf("slots in use %u, types %u %u %u %u, pins %u %u %u %u, outputs on %u\n",
               (unsigned)get(VC_OUTPUT_SLOT_COUNT, 0), (unsigned)get(VC_OUTPUT_TYPE, 0), (unsigned)get(VC_OUTPUT_TYPE, 1),
               (unsigned)get(VC_OUTPUT_TYPE, 2), (unsigned)get(VC_OUTPUT_TYPE, 3), (unsigned)get(VC_OUTPUT_PIN, 0),
               (unsigned)get(VC_OUTPUT_PIN, 1), (unsigned)get(VC_OUTPUT_PIN, 2), (unsigned)get(VC_OUTPUT_PIN, 3),
               (unsigned)get(VC_OUTPUT_ENABLE, 0));
        check(get(VC_SYS_CORE1_MODE, 0) == 0, "core 1 stays idle");
        setf(VC_ROUTE_MASTER_VOLUME, 0, 0.0f);      // the default is -20 dB
        set_alt(1);
        return 600;
    case 1:
        check_audio("48 kHz", 48000);
        since(&packets);
        return 1000;
    case 2: {
        uint32_t n48 = since(&packets);
        check(n48 > 46000 && n48 < 50000, "%u frames in a second", (unsigned)n48);
        set_alt(0);
        set_rate(96000);
        return 100;
    }
    case 3:
        set_alt(1);
        return 600;
    case 4:
        check_audio("96 kHz", 96000);
        set_alt(0);
        set_rate(44100);
        set_alt(1);
        return 600;
    case 5:
        check_audio("44.1 kHz", 44100);
        set_rate(48000);        // with the stream open
        return 600;
    case 6:
        check_audio("back to 48 kHz", 48000);
        set8(VC_OUTPUT_SLOT_COUNT, 0, 4);
        return 400;
    case 7:
        check(get(VC_OUTPUT_SLOT_COUNT, 0) == 4, "four slots in use");
        for (uint16_t o = 2; o < 8; o++) {
            set8(VC_ROUTE_OUTPUT_ENABLE, o, 1);
        }
        set8(VC_OUTPUT_TYPE, 1, OUTPUT_TYPE_I2S);
        return 400;
    case 8:
        check(get(VC_OUTPUT_TYPE, 1) == OUTPUT_TYPE_I2S && output_types[1] == OUTPUT_TYPE_I2S, "slot 2 is I2S");
        check(get(VC_SYS_CORE1_MODE, 0) == 0, "core 1 stays idle with every output enabled");
        check_audio("mixed slots", 48000);
        set8(VC_OUTPUT_TYPE, 0, OUTPUT_TYPE_I2S);
        set8(VC_OUTPUT_ADAT_TX_ENABLE, 0, 1);
        set8(VC_CLOCK_MCK_ENABLE, 0, 1);
        return 400;
    case 9:
        check_audio("I2S, ADAT and MCK", 48000);
        check(get(VC_OUTPUT_ADAT_TX_ENABLE, 0) == 1 && get(VC_CLOCK_MCK_ENABLE, 0) == 1, "ADAT and MCK on");
        set8(VC_OUTPUT_TYPE, 0, OUTPUT_TYPE_SPDIF);
        set8(VC_OUTPUT_TYPE, 1, OUTPUT_TYPE_SPDIF);
        return 400;
    case 10:
        check_audio("all S/PDIF again", 48000);
        // DSP blocks, each on
        set8(VC_FX_CROSSFEED_ENABLE, 0, 1);
        set8(VC_DYN_LEVELLER_ENABLE, 0, 1);
        set8(VC_DYN_LOUDNESS_ENABLE, 0, 1);
        set8(VC_DYN_TONE_ENABLE, 0, 1);
        setf(VC_DYN_TONE_BASS, 0, 3.0f);
        set8(VC_FX_PSYBASS_ENABLE, 0, 1);
        set8(VC_FX_SUBHARM_ENABLE, 0, 1);
        return 500;
    case 11:
        check(out_peak(0) > 1000 && out_peak(0) <= 32767, "effects on: output peak %u", (unsigned)out_peak(0));
        set(VC_STORE_RESET_SOUND, 0, &zero, 0);
        return 500;
    case 12:
        check(get(VC_FX_CROSSFEED_ENABLE, 0) == 0, "sound reset turned the effects off");
        check_audio("after the reset", 48000);
        setf(VC_ROUTE_OUTPUT_GAIN, 0, -6.0206f);
        set(VC_STORE_PRESET_SAVE, 2, &zero, 0);
        return 500;
    case 13:
        check(out_peak(0) > 7000 && out_peak(0) < 9500, "gain of -6 dB: peak %u", (unsigned)out_peak(0));
        setf(VC_ROUTE_OUTPUT_GAIN, 0, 0.0f);
        return 200;
    case 14:
        check_audio("gain back", 48000);
        set(VC_STORE_PRESET_LOAD, 2, &zero, 0);
        return 500;
    case 15:
        check(out_peak(0) > 7000 && out_peak(0) < 9500, "preset 3 loaded: peak %u", (unsigned)out_peak(0));
        setf(VC_ROUTE_OUTPUT_GAIN, 0, 0.0f);
        set8(VC_INPUT_SOURCE, 0, INPUT_SOURCE_SPDIF);
        return 400;
    case 16:
        check(active_input_source == INPUT_SOURCE_SPDIF, "S/PDIF input, no signal");
        set8(VC_INPUT_SOURCE, 0, INPUT_SOURCE_USB);
        return 600;
    case 17:
        check_audio("USB after S/PDIF", 48000);
        // The bench receiver beside USB input, which owns DSPi's capture arena.
        check(spdif_rx_pi_monitor(true) && spdif_rx_pi_monitor(false), "the S/PDIF monitor runs beside USB");
        set8(VC_INPUT_ADAT_RX_PIN, 0, 20);
        set8(VC_INPUT_ADAT_RX_ENABLE, 0, 1);
        set8(VC_INPUT_SOURCE, 0, INPUT_SOURCE_ADAT);
        return 400;
    case 18:
        check(active_input_source == INPUT_SOURCE_ADAT, "ADAT input, no signal");
        set8(VC_INPUT_I2S_RX_CHANNELS, 0, 8);
        set8(VC_INPUT_I2S_RX_ENABLE, 0, 1);
        set8(VC_INPUT_SOURCE, 0, INPUT_SOURCE_I2S);
        return 400;
    case 19:
        check(active_input_source == INPUT_SOURCE_I2S, "I2S input");
        set8(VC_CLOCK_I2S_CLOCK_MODE, 0, 1);
        return 400;
    case 20:
        set8(VC_CLOCK_I2S_CLOCK_MODE, 0, 0);
        set8(VC_INPUT_SOURCE, 0, INPUT_SOURCE_USB);
        return 600;
    case 21:
        check_audio("USB after I2S", 48000);
        {
            uint8_t pwm = OUTPUT_TYPE_PWM;
            refuse8(VC_OUTPUT_TYPE, 3, pwm, VC_ERR_PIN_INVALID);    // GPIO 11 is not the PWM block's
        }
        // tools/pin_assign_check.py's moves and refusals.
        set8(VC_INPUT_I2S_RX_ENABLE, 0, 0);
        set8(VC_INPUT_ADAT_RX_ENABLE, 0, 0);
        refuse8(VC_OUTPUT_PIN, 0, 4, VC_ERR_PIN_INVALID);
        refuse8(VC_OUTPUT_PIN, 0, 24, VC_ERR_PIN_INVALID);
        refuse8(VC_OUTPUT_PIN, 0, 26, VC_ERR_PIN_INVALID);
        set8(VC_CLOCK_MCK_ENABLE, 0, 0);
        refuse8(VC_CLOCK_MCK_PIN, 0, 6, VC_ERR_PIN_INVALID);
        refuse8(VC_CLOCK_MCK_PIN, 0, 13, VC_ERR_PIN_INVALID);
        refuse8(VC_OUTPUT_ADAT_TX_PIN, 0, 24, VC_ERR_PIN_INVALID);
        refuse8(VC_INPUT_ADAT_RX_PIN, 0, 21, VC_ERR_PIN_INVALID);
        refuse8(VC_INPUT_I2S_RX_PIN, 0, 1, VC_ERR_PIN_INVALID);
        refuse8(VC_CLOCK_I2S_BCK_PIN, 0, 23, VC_ERR_PIN_INVALID);
        set8(VC_OUTPUT_PIN, 0, 17);
        set8(VC_CLOCK_I2S_BCK_PIN, 0, 18);
        set8(VC_OUTPUT_TYPE, 3, OUTPUT_TYPE_I2S);
        set8(VC_CLOCK_MCK_PIN, 0, 5);
        set8(VC_CLOCK_MCK_ENABLE, 0, 1);
        return 600;
    case 22:
        check(get(VC_OUTPUT_TYPE, 3) == OUTPUT_TYPE_I2S, "slot 4 is I2S on the moved clocks");
        refuse8(VC_CLOCK_I2S_BCK_PIN, 0, 12, VC_ERR_STATE);
        refuse8(VC_CLOCK_MCK_PIN, 0, 4, VC_ERR_STATE);
        check_audio("after the pin moves", 48000);
        set8(VC_CLOCK_MCK_ENABLE, 0, 0);
        set8(VC_CLOCK_MCK_PIN, 0, 4);
        set8(VC_OUTPUT_TYPE, 3, OUTPUT_TYPE_SPDIF);
        set8(VC_OUTPUT_PIN, 0, 8);
        return 1300;
    case 23:
        check_audio("pins back", 48000);
        set8(VC_CLOCK_I2S_BCK_PIN, 0, 12);
        print_meter("streaming");
        set_alt(0);
        return 1300;
    case 24: {
        print_meter("no stream");
        check(!usb_audio_stream_active(), "the stream stopped");
        SiggenConfig g = {.version = get(VC_MEAS_SIGGEN_CAPS, 0) & 0xFFu, .channel_mask = 1, .level_db = -6.0f, .p1 = 1000.0f};
        set(VC_MEAS_SIGGEN_CONFIG, 0, &g, sizeof(g));
        set(VC_MEAS_SIGGEN_START, 0, &zero, 0);
        return 500;
    }
    case 25:
        check(out_peak(0) > 14000 && out_peak(0) < 19000, "test signal with no stream: peak %u", (unsigned)out_peak(0));
        set(VC_MEAS_SIGGEN_STOP, 0, &zero, 0);
        set8(VC_SYS_LED, 0, 1);
        set(VC_STORE_SAVE_NOW, 0, &zero, 0);
        return 500;
    case 26:
        check(card().saves > 2 && card().failures == 0, "%u saves on the card, %u blocks", (unsigned)card().saves,
              (unsigned)card().blocks_written);
        send_kernel(300001, true);
        return 300;
    case 27:
        check(card().install == CARD_INSTALL_BAD_IMAGE, "a kernel with a wrong CRC is refused: %u", (unsigned)card().install);
        send_kernel(300001, false);
        return 300;
    case 28:
        check(card().install == CARD_INSTALL_DONE, "the kernel is on the card: %u", (unsigned)card().install);
        // For the second start.
        set8(VC_OUTPUT_PIN, 1, 17);
        set8(VC_CLOCK_I2S_BCK_PIN, 0, 18);
        set8(VC_OUTPUT_TYPE, 2, OUTPUT_TYPE_I2S);
        setf(VC_ROUTE_OUTPUT_GAIN, 0, -3.0f);
        set(VC_STORE_PRESET_NAME, 4, KEPT_NAME, sizeof(KEPT_NAME));
        return 300;
    case 29:
        set(VC_STORE_PRESET_SAVE, 4, &zero, 0);
        return 500;
    case 30: {
        uint8_t last_used[2] = {1, 0};
        set(VC_STORE_STARTUP, 0, last_used, 2);
        set(VC_STORE_SAVE_NOW, 0, &zero, 0);
        return 500;
    }
    case 31:
        if (no_card) {
            check(get(VC_STORE_DIRECTORY, 0) & 4u, "a preset saved without a card is there until the restart");
            break;
        }
        check(card().state == CARD_STORE_READY && card().failures == 0, "every save reached the card");
        card_refuses = true;
        set(VC_STORE_PRESET_SAVE, 6, &zero, 0);
        return 500;
    case 32:
        check(card().state == CARD_STORE_FAILED && card().failures > 0 && card().queued > 0, "the card refused the save");
        check(get(VC_STORE_SAVE_STATE, 0) & SAVE_F_WRITE_FAILED, "DSPi reports a failed write");
        card_refuses = false;
        return 1500;        // it is tried again every second
    case 33:
        check(card().state == CARD_STORE_READY && card().queued == 0, "the card has it now");
        check(!(get(VC_STORE_SAVE_STATE, 0) & SAVE_F_WRITE_FAILED), "and DSPi no longer reports a failure");
        set(VC_STORE_PRESET_LOAD, 4, &zero, 0);
        return 500;
    case 34:
        setf(VC_ROUTE_MASTER_VOLUME, 0, 0.0f);
        set_alt(1);
        return 800;
    case 35:        // a preset and device settings saved while the audio plays
        check(out_peak(0) > 10000, "playing before the saves: peak %u", (unsigned)out_peak(0));
        before_mutes = muted_passes;
        before_saves = card().saves;
        before_underruns = slot_underruns();
        set(VC_STORE_PRESET_SAVE, 4, &zero, 0);
        return 300;
    case 36: {
        uint8_t last_used[2] = {1, 0};
        set(VC_STORE_PRESET_NAME, 7, "Another", 8);
        set(VC_STORE_STARTUP, 0, last_used, 2);
        set(VC_STORE_SAVE_NOW, 0, &zero, 0);
        return 300;
    }
    case 37:
        check(card().saves >= before_saves + 2 && card().queued == 0, "both saves reached the card: %u",
              (unsigned)(card().saves - before_saves));
        check(muted_passes == before_mutes, "no mute around them: %u passes", (unsigned)(muted_passes - before_mutes));
        check(slot_underruns() == before_underruns, "no underrun: %u frames", (unsigned)(slot_underruns() - before_underruns));
        check(out_peak(0) > 10000, "still playing: peak %u", (unsigned)out_peak(0));
        printf("longest step on the card %u us, longest save %u us\n", (unsigned)card().step_max_us,
               (unsigned)card().save_max_us);
        set_alt(0);
        return 300;
    case 38:
        set(VC_STORE_SAVE_NOW, 0, &zero, 0);
        return 500;
    case 39:
        check(no_card || (card_store_sync() && card().state == CARD_STORE_READY), "all on the card");
        pin_level(21, true);
        pin_level(5, true);
        pin_level(6, true);
        bind_slot(0, (CsBinding){.type = CS_TYPE_BUTTON, .noun = CS_NOUN_LOUDNESS, .action = CS_ACT_TOGGLE,
                                 .gpio = {21, CS_GPIO_UNUSED}});
        return 50;
    case 40:
        bind_slot(1, (CsBinding){.type = CS_TYPE_LED, .noun = CS_NOUN_LOUDNESS, .action = CS_ACT_IND_EQUALS,
                                 .gpio = {26, CS_GPIO_UNUSED}, .value = 1});
        return 50;
    case 41:
        bind_slot(2, (CsBinding){.type = CS_TYPE_ENCODER, .noun = CS_NOUN_MASTER_VOLUME, .action = CS_ACT_STEP,
                                 .gpio = {5, 6}, .step = 256});
        return 50;
    case 42:        // an EEPROM stands in for the display: it takes every byte
        bind_slot(3, (CsBinding){.type = CS_TYPE_DISPLAY, .gpio = {2, 3}, .index = CS_DISP_MODEL_SSD1306_128X64,
                                 .value = 0x50});
        return 700;
    case 43:
        for (uint8_t s = 0; s < 4; s++) {
            check(slot_result(s) == 0, "control %u accepted: %u", s, (unsigned)slot_result(s));
        }
        check(!get(VC_DYN_LOUDNESS_ENABLE, 0) && !pin_high(26), "loudness off, LED off");
        pin_level(21, false);
        return 100;
    case 44:
        pin_level(21, true);
        return 600;
    case 45:
        check((get(VC_DYN_LOUDNESS_ENABLE, 0) & 0xFFu) == 1, "the button turned loudness on");
        check(pin_high(26), "and the LED: function select %08x", (unsigned)*(volatile uint32_t *)0x3F200008u);
        pin_level(21, false);
        return 100;
    case 46:
        pin_level(21, true);
        return 600;
    case 47:
        check(!(get(VC_DYN_LOUDNESS_ENABLE, 0) & 0xFFu) && !pin_high(26), "and off again");
        setf(VC_ROUTE_MASTER_VOLUME, 0, -20.0f);
        return 100;
    case 48: case 49: case 50: case 51: case 52: case 53: case 54: case 55: {     // two detents
        static const uint8_t ab[4] = {1, 0, 2, 3};
        pin_level(5, ab[n & 3u] >> 1);
        pin_level(6, ab[n & 3u] & 1);
        return 20;
    }
    case 56: {
        float db = master_db();
        check(fabsf(fabsf(db + 20.0f) - 2.0f) < 0.1f, "two encoder steps of 1 dB from -20: %d/10 dB", (int)(db * 10.0f));
        i2c_pi_status_t i;
        i2c_pi_status(&i);
        printf("display: %u transfers, %u bytes, %u aborts, core %u Hz\n", (unsigned)i.transfers, (unsigned)i.bytes,
               (unsigned)i.aborts, (unsigned)i.core_hz);
        uint32_t d = get(VC_CS_DISPLAY_STATUS, 0);
        check((d & 0xFFu) == 2 && i.bytes > 1000 && !i.aborts, "the display is live: state %u", (unsigned)(d & 0xFFu));
        setf(VC_ROUTE_MASTER_VOLUME, 0, 0.0f);
        bind_slot(3, (CsBinding){.type = CS_TYPE_DISPLAY, .gpio = {2, 3}, .index = CS_DISP_MODEL_SSD1306_128X64});
        return 500;
    }
    case 57: {      // nothing answers at the panel's own address
        i2c_pi_status_t i;
        i2c_pi_status(&i);
        check((get(VC_CS_DISPLAY_STATUS, 0) & 0xFFu) == 3 && i.aborts, "a display that is not there is reported");
        bind_slot(3, (CsBinding){.type = CS_TYPE_NONE, .gpio = {CS_GPIO_UNUSED, CS_GPIO_UNUSED}});
        return 50;
    }
    case 58:
        bind_slot(2, (CsBinding){.type = CS_TYPE_NONE, .gpio = {CS_GPIO_UNUSED, CS_GPIO_UNUSED}});
        return 50;
    case 59:
        bind_slot(0, (CsBinding){.type = CS_TYPE_NONE, .gpio = {CS_GPIO_UNUSED, CS_GPIO_UNUSED}});
        return 50;
    case 60:        // dimmed outputs: 25%, 70%, 10% with the sense reversed, and an LED at half brightness
        bind_slot(4, dimmed(5, 0, 25));
        return 50;
    case 61:
        bind_slot(5, dimmed(14, 0, 70));
        return 50;
    case 62:
        bind_slot(6, dimmed(15, CS_FLAG_INVERT, 10));
        return 50;
    case 63:
        bind_slot(7, (CsBinding){.type = CS_TYPE_LED_PWM, .noun = CS_NOUN_LOUDNESS, .action = CS_ACT_IND_EQUALS,
                                 .gpio = {27, CS_GPIO_UNUSED}, .value = 0, .base_bright = 50});
        return 100;
    case 64: {
        pwm_pi_status_t a, b;
        pwm_pi_status(&a);
        uint32_t t0 = board_micros();
        uint32_t d[4] = {pin_duty(5), pin_duty(14), pin_duty(15), pin_duty(27)};
        uint32_t us = board_micros() - t0;
        pwm_pi_status(&b);
        uint32_t hz = (uint32_t)((uint64_t)(b.periods - a.periods) * 1000000u / us);
        printf("PWM: %u Hz, %u edges a period, latest %u ns\n", (unsigned)hz,
               (unsigned)((b.edges - a.edges) / (b.periods - a.periods + !(b.periods - a.periods))), (unsigned)b.late_ns);
        for (uint8_t s = 4; s < 8; s++) {
            check(slot_result(s) == 0, "dimmed output %u accepted: %u", s, (unsigned)slot_result(s));
        }
        check(near(d[0], 250) && near(d[1], 700) && near(d[2], 900) && near(d[3], 500),
              "on for 25, 70, 90 and 50%%: %u %u %u %u tenths", (unsigned)d[0], (unsigned)d[1], (unsigned)d[2],
              (unsigned)d[3]);
        check((hz > 2450 && hz < 2650) || !EXACT_TIME, "the rate, 2544 Hz with this timer: %u", (unsigned)hz);
        set8(VC_DYN_LOUDNESS_ENABLE, 0, 1);
        int16_t all = 100 * 256;
        set(VC_CS_AUX_LEVEL, 4, &all, sizeof(all));
        return 50;
    }
    case 65:
        bind_slot(5, (CsBinding){.type = CS_TYPE_LED, .noun = CS_NOUN_LOUDNESS, .action = CS_ACT_IND_EQUALS,
                                 .gpio = {14, CS_GPIO_UNUSED}, .value = 0});
        return 100;
    case 66: {
        uint32_t d[4] = {pin_duty(5), pin_duty(14), pin_duty(15), pin_duty(27)};
        check(d[0] == 1000 && !d[1] && near(d[2], 900) && !d[3], "full on, a plain LED off, 90%%, off: %u %u %u %u",
              (unsigned)d[0], (unsigned)d[1], (unsigned)d[2], (unsigned)d[3]);
        bind_slot(6, (CsBinding){.type = CS_TYPE_NONE, .gpio = {CS_GPIO_UNUSED, CS_GPIO_UNUSED}});
        return 300;     // from before the pins were watched
    }
    case 67: {
        pwm_pi_status_t a, b;
        pwm_pi_status(&a);
        uint32_t d = pin_duty(5);
        pwm_pi_status(&b);
        check(d == 1000 && a.edges == b.edges, "with no pin part-way the timer stops");
        check((*(volatile uint32_t *)0x3F200004u >> 15 & 7u) == 0, "a released pin is an input");
        set8(VC_DYN_LOUDNESS_ENABLE, 0, 0);
        return 150;
    }
    case 68: case 69: case 70:
        bind_slot((uint8_t)(n == 68 ? 4 : n == 69 ? 5 : 7),
                  (CsBinding){.type = CS_TYPE_NONE, .gpio = {CS_GPIO_UNUSED, CS_GPIO_UNUSED}});
        return 50;
    case 71:        // the PWM block's pin. QEMU has the clock and the pin's function, but no PWM block
        bind_slot(4, dimmed(12, 0, 50));
        return 100;
    case 72: {
        pwm_pi_status_t a;
        pwm_pi_status(&a);
        uint32_t fsel = *(volatile uint32_t *)0x3F200004u >> 6 & 7u, ctl = *(volatile uint32_t *)0x3F1010A0u,
                 div = *(volatile uint32_t *)0x3F1010A4u;
        check(slot_result(4) == 0 && a.block_pins == 1u << 12 && fsel == 4, "GPIO 12 is on the PWM block: %u %08x %u",
              (unsigned)slot_result(4), (unsigned)a.block_pins, (unsigned)fsel);
        check((ctl & 0x1Fu) == 0x16u && (div & 0xFFFFFFu) == 12u << 12, "its clock is PLLD / 12: %08x %08x", (unsigned)ctl,
              (unsigned)div);
        bind_slot(4, (CsBinding){.type = CS_TYPE_NONE, .gpio = {CS_GPIO_UNUSED, CS_GPIO_UNUSED}});
        return 50;
    }
    case 73:
        check((*(volatile uint32_t *)0x3F200004u >> 6 & 7u) == 0, "and an input when released");
        set(VC_STORE_SAVE_NOW, 0, &zero, 0);
        return 500;
    case 74:
        check(no_card || card_store_sync(), "the controls are on the card");
        set(VC_XPORT_UART_CONFIG, 0, &(UartCtrlConfig){1, 14, 15, 1, 1000000}, sizeof(UartCtrlConfig));
        return 100;
    case 75:
        uart_ask(2, VC_DYN_LOUDNESS_ENABLE, 0, 0, 0);
        return 50;
    case 76:
        uart_replies[0] = uart_reply();
        uart_ask(1, VC_DYN_LOUDNESS_ENABLE, (const uint8_t *)"\1", 1, 0);
        return 50;
    case 77:        // the reply, and the notification of the change
        uart_replies[1] = uart_reply();
        uart_replies[1].whole = get(VC_DYN_LOUDNESS_ENABLE, 0) & 1u;
        uart_ask(2, VC_STORE_ALL_PARAMS, 0, 0, 0);
        return 400;
    case 78:
        uart_replies[2] = uart_reply();
        uart_ask(2, VC_DYN_LOUDNESS_ENABLE, 0, 0, 1);
        return 50;
    case 79:
        uart_replies[3] = uart_reply();
        uart_bench_send(0, false);
        vc_set(CTRL_SOURCE_USB, VC_DYN_LOUDNESS_ENABLE, 0, &zero, 1);
        return 50;
    case 80:
        uart_replies[4] = uart_reply();
        uart_replies[5].status = get(VC_XPORT_STATUS, 0);
        vc_set(CTRL_SOURCE_USB, VC_XPORT_UART_CONFIG, 0, &(UartCtrlConfig){0, 14, 15, 0, 1000000}, sizeof(UartCtrlConfig));
        return 100;
    case 81: {
        const uart_reply_t *r = uart_replies;
        check((r[5].status & 0xFFFFu) == 0x0100u, "the UART interface came up: %04x", (unsigned)(r[5].status & 0xFFFFu));
        check(r[0].whole && r[0].type == 0x82 && !r[0].status && r[0].len == 1 && !r[0].first, "it reads loudness: %x %x %u %x",
              (unsigned)r[0].type, (unsigned)r[0].status, (unsigned)r[0].len, (unsigned)r[0].first);
        check(r[1].whole && r[1].type == 0x81 && !r[1].status, "and turns it on: %x %x", (unsigned)r[1].type, (unsigned)r[1].status);
        check(r[2].whole && r[2].type == 0x82 && !r[2].status && r[2].len == sizeof(WireBulkParams), "every parameter in one reply: %u",
              (unsigned)r[2].len);
        check(r[3].whole && r[3].status == CTRL_STATUS_CRC_ERROR, "a damaged request is refused: %x", (unsigned)r[3].status);
        check(r[4].whole && r[4].type == 0x40, "a change over USB is reported: %x, %u bytes", (unsigned)r[4].type,
              (unsigned)r[4].len);
        check(!(get(VC_XPORT_STATUS, 0) & 0xFF00u), "and it is off again, with the log back");
        // Slot 1 as a PWM output, with a dimmed pin on the PWM block before it.
        set8(VC_OUTPUT_TYPE, 2, OUTPUT_TYPE_SPDIF);
        set_alt(1);
        return 1000;
    }
    case 82:
        set8(VC_CLOCK_I2S_BCK_PIN, 0, 22);
        bind_slot(4, dimmed(12, 0, 50));
        return 100;
    case 83:
        check(pin_function(12) == 4, "GPIO 12 is dimmed by the block");
        pwm_old_pin[0] = (uint8_t)get(VC_OUTPUT_PIN, 0);
        pwm_old_pin[1] = (uint8_t)get(VC_OUTPUT_PIN, 1);
        set8(VC_OUTPUT_PIN, 0, 18);
        set8(VC_OUTPUT_TYPE, 0, OUTPUT_TYPE_PWM);
        return 1000;
    case 84: {
        pwm_pi_status_t a;
        pwm_pi_status(&a);
        check(output_types[0] == OUTPUT_TYPE_PWM && pin_function(18) == 2 && pin_function(19) == 2, "slot 1 is PWM on 18 and 19: %u %u %u",
              output_types[0], (unsigned)pin_function(18), (unsigned)pin_function(19));
        check(!a.block_pins && pin_function(12) == 1 && slot_result(4) == 0, "GPIO 12 is dimmed by the timer: %u %x",
              (unsigned)pin_function(12), (unsigned)a.block_pins);
        check_pwm("PWM", 48000, 8, 0);
        refuse8(VC_OUTPUT_TYPE, 1, OUTPUT_TYPE_PWM, VC_ERR_PIN_INVALID);
        bind_slot(4, (CsBinding){.type = CS_TYPE_NONE, .gpio = {CS_GPIO_UNUSED, CS_GPIO_UNUSED}});
        return 50;
    }
    case 85:
        set8(VC_OUTPUT_PIN, 1, 13);
        refuse8(VC_OUTPUT_TYPE, 1, OUTPUT_TYPE_PWM, VC_ERR_PIN_IN_USE);     // the block plays one slot
        set8(VC_OUTPUT_PIN, 1, pwm_old_pin[1]);
        set8(VC_OUTPUT_PWM_LEVEL, 0, OUTPUT_PWM_LEVEL_HIGH);
        set8(VC_OUTPUT_PIN, 0, 13);
        return 1000;
    case 86:
        check(get(VC_OUTPUT_PIN_R, 0) == 12 && pin_function(13) == 4 && pin_function(12) == 4 && !pin_function(18) && !pin_function(19),
              "moved to 13 and %u: %u %u, %u %u", (unsigned)get(VC_OUTPUT_PIN_R, 0), (unsigned)pin_function(13),
              (unsigned)pin_function(12), (unsigned)pin_function(18), (unsigned)pin_function(19));
        check_pwm("PWM moved", 48000, 8, 1);
        set_alt(0);
        set_rate(96000);
        set_alt(1);
        return 1300;
    case 87:
        check_pwm("PWM at 96 kHz", 96000, 4, 1);
        set_alt(0);
        set_rate(44100);
        set_alt(1);
        return 1300;
    case 88:
        check_pwm("PWM at 44.1 kHz", 44100, 8, 1);
        printf("PWM slot: %u stream starts\n", (unsigned)pulse_starts);
        set8(VC_OUTPUT_TYPE, 0, OUTPUT_TYPE_SPDIF);
        return 1000;
    case 89:        // DSPi judges a pin as the PWM's until the switch is made
        set8(VC_OUTPUT_PIN, 0, pwm_old_pin[0]);
        return 1000;
    case 90: {
        pwm_out_status_t out;
        shim_pwm_status(&out, false);
        check(!out.running && !pin_function(12) && !pin_function(13), "the slot is S/PDIF again: %x, %u %u", (unsigned)out.running,
              (unsigned)pin_function(12), (unsigned)pin_function(13));
        check_slot1("S/PDIF after PWM", 44100);
        set_alt(0);
        set8(VC_CLOCK_I2S_BCK_PIN, 0, 18);      // as it was, for the second start
        set8(VC_OUTPUT_TYPE, 2, OUTPUT_TYPE_I2S);
        return 600;
    }
    case 91:
        set(VC_STORE_SAVE_NOW, 0, &zero, 0);
        return 500;
    case 92:
        check(no_card || card_store_sync(), "the wiring is back on the card");
        break;
    default:
        return 1000;
    }
    printf("%u blocks refused (the emulator's bursts)\n", (unsigned)output_ring_drops);
    printf("%s: %u checks, %u failed\n", failures ? "FAILED" : "PASS", (unsigned)checks, (unsigned)failures);
    return 1000;
}

// A start as the firmware update drive (run_qemu_boot.sh leaves its marker in RAM): the test is the host, and
// writes UF2 blocks to the disk. The script then compares kernel.img on the card with the image sent.
#define DRIVE_IMAGE 200001u
int32_t tud_msc_read10_cb(uint8_t lun, uint32_t lba, uint32_t offset, void *buf, uint32_t size);
int32_t tud_msc_write10_cb(uint8_t lun, uint32_t lba, uint32_t offset, uint8_t *buf, uint32_t size);
static uint32_t drive_at, drive_connects, drive_disconnects;

static void drive_block(uint32_t lba, uint32_t n, uint32_t family, uint32_t crc) {
    static uint32_t b[128];
    memset(b, 0, sizeof(b));
    b[0] = 0x0A324655u, b[1] = 0x9E5D5157u, b[2] = 0xA000u, b[3] = 0x8000u + n * 256u, b[4] = 256u, b[5] = n;
    b[6] = (DRIVE_IMAGE + 255u) / 256u, b[7] = family, b[127] = 0x0AB16F30u;
    b[72] = 0x4453500Cu, b[73] = DRIVE_IMAGE, b[74] = crc;
    memcpy(&b[8], (const uint8_t *)0x8000u + n * 256u, 256);
    if (n == b[6] - 1u) {
        memset((uint8_t *)&b[8] + DRIVE_IMAGE % 256u, 0, 256u - DRIVE_IMAGE % 256u);
    }
    failures += tud_msc_write10_cb(0, lba, 0, (uint8_t *)b, 512) != 512;
}

static bool drive_says(const char *name) {      // its root directory has this file
    static uint8_t root[512];
    if (tud_msc_read10_cb(0, 65, 0, root, sizeof(root)) != 512) {
        return false;
    }
    for (uint32_t i = 0; i < 16u; i++) {
        if (memcmp(root + i * 32u, name, 11) == 0) {
            return true;
        }
    }
    return false;
}

static void drive_step(void) {
    const uint32_t crc = crc32_update(0, (const void *)0x8000u, DRIVE_IMAGE), blocks = (DRIVE_IMAGE + 255u) / 256u;
    if (drive_at == 0) {
        uart_set_buffered(0);
        check(drive_says("INFO_UF2TXT") && !drive_says("FAILED  TXT"), "the drive has its information file");
        check(tud_msc_read10_cb(0, 64000, 0, (void *)&drive_at, 4) < 0, "nothing past the end of the disk");
        drive_block(300, 0, 0xE48BFF59u, crc);
        drive_at = 1;
    } else if (drive_at == 1 && drive_connects == 1) {
        check(drive_says("FAILED  TXT"), "an RP2350's file is refused, and the drive says so");
        for (uint32_t n = 0; n < blocks; n++) {
            drive_block(400 + n, n, 0x5A32D591u, crc ^ 1u);
        }
        drive_at = 2;
    } else if (drive_at == 2 && drive_connects == 2) {
        check(drive_says("FAILED  TXT"), "a file with a wrong CRC is refused");
        for (uint32_t n = blocks; n--;) {       // last block first
            drive_block(400 + n, n, 0x5A32D591u, crc);
        }
        drive_at = 3;
    }
}

void __wrap_tud_connect(void) {
    drive_connects++;
}
void __wrap_tud_disconnect(void) {
    drive_disconnects++;
}
void __real_board_reboot(void);
void __wrap_board_reboot(void) {
    card_store_status_t cs;
    card_store_status(&cs);
    if (drive_at) {
        check(drive_at == 3 && drive_disconnects == 3, "it restarts after the right file only");
        check(cs.install == CARD_INSTALL_DONE, "the file is on the card");
        printf("%s: %u checks, %u failed\n", failures ? "FAILED" : "PASS", (unsigned)checks, (unsigned)failures);
    }
    __real_board_reboot();
}

// Once a pass of the main loop, in place of moving the log: the log is written out at once here.
void __wrap_uart_poll(void) {
    if (strstr(usb_product_used, "update")) {
        drive_step();
        return;
    }
    static bool first = true;
    if (first) {
        first = false;
        uart_set_buffered(0);
        printf("main loop running\n");
    }
    muted_passes += preset_loading;
    pulses_poll();
    uint32_t now = board_micros() / 1000u;
    static bool observing;
    if ((int32_t)(now + 150u - wait_until_ms) >= 0) {
        observe(!observing);
        observing = true;
    }
    if ((int32_t)(now - wait_until_ms) >= 0) {
        observing = false;
        wait_until_ms = now + run_step(step++);
    }
}
