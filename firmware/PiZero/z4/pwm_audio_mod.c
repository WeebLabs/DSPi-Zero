// Stereo samples to pulse widths for the Pi's PWM block, whose pulses all start at the start of their period.
//
// Only the end of a pulse moves, so a width taken from the sample at a fixed point would distort: the end is
// late by the width itself. Here a pulse ends where the signal, drawn as a smooth curve between the samples,
// says it should at that very moment (natural sampling), which leaves no distortion in the audio band. The
// curve is the cubic B-spline DSPi's own modulator uses, with the same prefilter, and the same third-order
// noise shaper rounds each width to whole steps.
//
// It has no delay: a frame's pulses play the curve from that sample to the next.

#include "pwm_audio_mod.h"

#include <arm_neon.h>

#define HALF (1 << 19)      // rounds a width to the nearest step

void pwm_audio_mod_reset(pwm_audio_mod_t *m) {
    for (uint32_t c = 0; c < 2u; c++) {
        m->z[c][0] = HALF;
        m->z[c][1] = HALF - (3 * HALF - (HALF >> 4));
        m->z[c][2] = HALF;
    }
}

// Spline coefficients for n samples from x on, which needs 4 samples each side.
static void prefilter(const float *x, float *c, uint32_t n) {
    for (uint32_t i = 0; i < n; i += 4u) {
        const float *p = x + i;
        float32x4_t v = vmulq_n_f32(vld1q_f32(p), 1.7255390f);
        v = vmlaq_n_f32(v, vaddq_f32(vld1q_f32(p - 1), vld1q_f32(p + 1)), -0.4623569f);
        v = vmlaq_n_f32(v, vaddq_f32(vld1q_f32(p - 2), vld1q_f32(p + 2)), 0.1238882f);
        v = vmlaq_n_f32(v, vaddq_f32(vld1q_f32(p - 3), vld1q_f32(p + 3)), -0.0331957f);
        v = vmlaq_n_f32(v, vaddq_f32(vld1q_f32(p - 4), vld1q_f32(p + 4)), 0.0088948f);
        vst1q_f32(c + i, v);
    }
}

// A frame's signal around 0 is a[0] + a[1] t + a[2] t^2 + a[3] t^3, with t in pulses of 1/p frames, from this
// sample to the next. 4 frames at a time from their spline coefficients.
static void polynomials(const float *c, float a[][4], uint32_t n, float p) {
    const float p2 = p * p, p3 = p2 * p;
    for (uint32_t i = 0; i < n; i += 4u) {
        float32x4_t c0 = vld1q_f32(c + i), c1 = vld1q_f32(c + i + 1), c2 = vld1q_f32(c + i + 2), c3 = vld1q_f32(c + i + 3);
        float32x4_t sum = vaddq_f32(c0, c2);
        float32x4x4_t out;
        out.val[0] = vmlaq_n_f32(vmulq_n_f32(sum, 1.0f / 6.0f), c1, 4.0f / 6.0f);
        out.val[1] = vmulq_n_f32(vsubq_f32(c2, c0), 0.5f * p);
        out.val[2] = vmlsq_n_f32(vmulq_n_f32(sum, 0.5f * p2), c1, p2);
        out.val[3] = vmlaq_n_f32(vmulq_n_f32(vsubq_f32(c3, c0), p3 / 6.0f), vsubq_f32(c1, c2), p3 * 0.5f);
        vst4q_f32(a[i], out);
    }
}

// The middles of 4 pulses, and their squares and cubes.
typedef struct {
    float32x4_t t, t2, t3;
} middles_t;

// The widths of 4 pulses, in 1/2^20 steps. A width w, less a half, solves w = y + s w + h w^2 + q w^3: the signal
// where the pulse ends, from its value and slopes at the middle. One Newton step ends it, with g for 1 / (1 - s).
static inline __attribute__((always_inline)) int32x4_t widths(float32x4_t a, middles_t m) {
    const float32x4_t one = vdupq_n_f32(1.0f), half = vdupq_n_f32((float)(PWM_AUDIO_STEPS / 2u));
    float32x4_t b = vmulq_f32(a, (float32x4_t){1.0f, 1.0f, 2.0f, 3.0f});
    float32x2_t lo = vget_low_f32(a), hi = vget_high_f32(a), bh = vget_high_f32(b);
    float32x4_t y = vmlaq_lane_f32(vdupq_lane_f32(lo, 0), m.t, lo, 1);
    float32x4_t s = vmlaq_lane_f32(vdupq_lane_f32(lo, 1), m.t, bh, 0);
    float32x4_t h = vmlaq_lane_f32(vdupq_lane_f32(hi, 0), m.t, bh, 1);
    y = vmlaq_lane_f32(y, m.t2, hi, 0);
    s = vmlaq_lane_f32(s, m.t2, bh, 1);
    y = vmlaq_lane_f32(y, m.t3, hi, 1);
    float32x4_t g = vfmaq_f32(one, s, vaddq_f32(one, s));
    float32x4_t w = vmulq_f32(y, g);
    float32x4_t r = vmlaq_lane_f32(h, w, hi, 1);
    r = vfmaq_f32(s, w, r);
    r = vfmaq_f32(vsubq_f32(y, w), w, r);
    w = vfmaq_f32(w, r, g);
    return vcvtq_n_s32_f32(vmlaq_n_f32(half, w, (float)PWM_AUDIO_STEPS), 20);
}

// n frames of k pairs, from both channels' polynomials in the order of the words. Every frame's first 4 pulses, then
// every frame's second 4: one pass with both has more in hand than there are registers.
static void frames(float a[2][PWM_AUDIO_BLOCK + 3u][4], uint32_t n, uint32_t k, int32_t *to) {
    for (uint32_t j = 0; j < k; j += 4u, to += 8) {
        middles_t m = {.t = vaddq_f32((float32x4_t){0.5f, 1.5f, 2.5f, 3.5f}, vdupq_n_f32((float)j))};
        m.t2 = vmulq_f32(m.t, m.t);
        m.t3 = vmulq_f32(m.t2, m.t);
        for (uint32_t f = 0; f < n; f++) {
            int32x4x2_t v = {{widths(vld1q_f32(a[0][f]), m), widths(vld1q_f32(a[1][f]), m)}};
            vst2q_s32(to + f * 2u * k, v);
        }
    }
}

// A width to whole steps, 0 to 255: the block takes more than PWM_AUDIO_STEPS as all of them.
static inline uint32_t steps(int32_t t) {
#if defined(__arm__)
    uint32_t q;
    __asm__("usat %0, #8, %1, asr #20" : "=r"(q) : "r"(t));
    return q;
#else
    t >>= 20;
    return t < 0 ? 0 : t > 255 ? 255 : (uint32_t)t;
#endif
}

// Third-order noise shaper with a zero pair near 15 kHz, DSPi's quant3() with its three errors held as sums.
#define SHAPE(z1, z2, z3, v)                     \
    do {                                         \
        int32_t t_ = (v) + z1, e_, c_;           \
        (v) = (int32_t)steps(t_);                \
        e_ = t_ & 0xFFFFF;                       \
        c_ = e_ + (e_ << 1) - (e_ >> 4);         \
        z1 = z2 + c_;                            \
        z2 = z3 - c_;                            \
        z3 = e_;                                 \
    } while (0)

static void shape(pwm_audio_mod_t *m, int32_t *v, uint32_t pairs, uint32_t first) {
    int32_t a1 = m->z[first][0], a2 = m->z[first][1], a3 = m->z[first][2];
    int32_t b1 = m->z[!first][0], b2 = m->z[!first][1], b3 = m->z[!first][2];
    for (int32_t *end = v + 2u * pairs; v != end; v += 4) {
        int32_t v0 = v[0], v1 = v[1], v2 = v[2], v3 = v[3];
        SHAPE(a1, a2, a3, v0);
        SHAPE(b1, b2, b3, v1);
        SHAPE(a1, a2, a3, v2);
        SHAPE(b1, b2, b3, v3);
        v[0] = v0, v[1] = v1, v[2] = v2, v[3] = v3;
    }
    m->z[first][0] = a1, m->z[first][1] = a2, m->z[first][2] = a3;
    m->z[!first][0] = b1, m->z[!first][1] = b2, m->z[!first][2] = b3;
}

static bool silent(const float *x, uint32_t n) {
    float32x4_t any = vabsq_f32(vld1q_f32(x + n - 4u));
    for (uint32_t i = 0; i < n - 4u; i += 4u) {
        any = vmaxq_f32(any, vabsq_f32(vld1q_f32(x + i)));
    }
    float32x2_t top = vpmax_f32(vget_low_f32(any), vget_high_f32(any));
    return vget_lane_f32(vpmax_f32(top, top), 0) == 0.0f;
}

void pwm_audio_mod_run(pwm_audio_mod_t *m, const float *const x[2], uint32_t n, uint32_t k, bool swap,
                       uint32_t *out) {
    const uint32_t need = n + PWM_AUDIO_BEFORE + PWM_AUDIO_AFTER, words = 2u * k * n;
    if (silent(x[0], need) && silent(x[1], need)) {     // half-width pulses
        const uint32x4_t idle = vdupq_n_u32(PWM_AUDIO_STEPS / 2u);
        for (uint32_t i = 0; i < words; i += 4u) {
            vst1q_u32(out + i, idle);
        }
        pwm_audio_mod_reset(m);
        return;
    }
    float c[PWM_AUDIO_BLOCK + 8u] __attribute__((aligned(16)));        // from the sample before the first frame
    float a[2][PWM_AUDIO_BLOCK + 3u][4] __attribute__((aligned(16)));
    int32_t v[2u * PWM_AUDIO_K_MAX * PWM_AUDIO_BLOCK] __attribute__((aligned(64)));
    for (uint32_t ch = 0; ch < 2u; ch++) {
        prefilter(x[ch] + PWM_AUDIO_BEFORE - 1u, c, n + 3u);
        polynomials(c, a[ch != swap], n, 1.0f / (float)k);      // in the order of the words
    }
    frames(a, n, k, v);
    shape(m, v, k * n, swap);
    for (uint32_t i = 0; i < words; i += 8u) {      // the ring is not cached, so in wide stores
        vst1q_u32(out + i, vld1q_u32((const uint32_t *)v + i));
        vst1q_u32(out + i + 4u, vld1q_u32((const uint32_t *)v + i + 4u));
    }
}
