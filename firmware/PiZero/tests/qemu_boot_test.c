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
#include "crc32.h"
#include "save_policy.h"
#include "usb_audio.h"
#include "vc_core.h"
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
            refuse8(VC_OUTPUT_TYPE, 3, pwm, VC_ERR_STATE);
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
        check(card_store_sync() && card().state == CARD_STORE_READY, "all on the card");
        break;
    default:
        return 1000;
    }
    printf("%u blocks refused (the emulator's bursts)\n", (unsigned)output_ring_drops);
    printf("%s: %u checks, %u failed\n", failures ? "FAILED" : "PASS", (unsigned)checks, (unsigned)failures);
    return 1000;
}

// Once a pass of the main loop, in place of moving the log: the log is written out at once here.
void __wrap_uart_poll(void) {
    static bool first = true;
    if (first) {
        first = false;
        uart_set_buffered(0);
        printf("main loop running\n");
    }
    muted_passes += preset_loading;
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
