#include <lv2/core/lv2.h>
#include <math.h>
#include <stdlib.h>
#include <string.h>

/*
 * Grumpy Chorus — clean, warm, wide chorus.
 *
 * Inspired by the Boss CE-1 / CE-2 analog chorus character:
 *   - two internal voices (L/R) modulated by LFOs 180° out of phase
 *     for a rich, wide chorus character
 *   - stereo-in / stereo-out interface; mono sources are duplicated by
 *     the host and still produce width from the inverted LFOs
 *   - a warmth (high-cut) control so it stays clean and smooth on
 *     guitar, Wurlitzer, Rhodes, etc.
 *   - subtle feedback/regeneration for a little vintage body
 *
 * Ports:
 *   0  in_l   (audio, left input)
 *   1  out_l  (audio, left output)
 *   2  rate   (control, 0..1 -> ~0.03 Hz .. 8 Hz, log taper)
 *   3  depth  (control, 0..1)
 *   4  mix    (control, 0..1 dry/wet)
 *   5  warmth (control, 0..1 high-cut on the wet signal; higher = warmer)
 *   6  feedback (control, 0..1 subtle regeneration into the delay lines)
 *   7  in_r   (audio, right input)
 *   8  out_r  (audio, right output)
 */

#define MAX_DELAY_SAMPLES 4096
#define BUFFER_MASK (MAX_DELAY_SAMPLES - 1)
#define ANTI_DENORMAL 1e-15f

typedef struct {
    /* audio ports */
    const float* in_l;
    const float* in_r;
    float* out_l;
    float* out_r;

    /* control ports */
    const float* rate;
    const float* depth;
    const float* mix;
    const float* warmth;
    const float* feedback;

    /* delay lines (two internal voices) */
    float* buf_l;
    float* buf_r;
    uint32_t write_ptr;

    /* LFO quadrature state; the R voice uses -lfo (180° out of phase).
     * A rotation recurrence avoids sinf() in the sample loop. */
    float lfo_sin;
    float lfo_cos;
    uint32_t lfo_norm_counter;

    /* one-pole lowpass state per voice (warmth) */
    float lp_state_l;
    float lp_state_r;

    double sample_rate;
} Chorus;

static LV2_Handle instantiate(const LV2_Descriptor* desc, double rate,
                              const char* path, const LV2_Feature* const* features) {
    (void)desc; (void)path; (void)features;
    Chorus* self = (Chorus*)calloc(1, sizeof(Chorus));
    if (!self) return NULL;
    self->sample_rate = rate;
    self->write_ptr = 0;
    self->lfo_sin = 0.0f;
    self->lfo_cos = 1.0f;
    self->lfo_norm_counter = 0;
    self->lp_state_l = 0.0f;
    self->lp_state_r = 0.0f;
    self->buf_l = (float*)calloc(MAX_DELAY_SAMPLES, sizeof(float));
    self->buf_r = (float*)calloc(MAX_DELAY_SAMPLES, sizeof(float));
    if (!self->buf_l || !self->buf_r) {
        free(self->buf_l);
        free(self->buf_r);
        free(self);
        return NULL;
    }
    return (LV2_Handle)self;
}

static void connect_port(LV2_Handle instance, uint32_t port, void* data) {
    Chorus* self = (Chorus*)instance;
    switch (port) {
        case 0: self->in_l     = (const float*)data; break;
        case 1: self->out_l    = (float*)data;       break;
        case 2: self->rate     = (const float*)data; break;
        case 3: self->depth    = (const float*)data; break;
        case 4: self->mix      = (const float*)data; break;
        case 5: self->warmth   = (const float*)data; break;
        case 6: self->feedback = (const float*)data; break;
        case 7: self->in_r     = (const float*)data; break;
        case 8: self->out_r    = (float*)data;       break;
    }
}

static void activate(LV2_Handle instance) {
    Chorus* self = (Chorus*)instance;
    if (!self) return;
    if (self->buf_l) memset(self->buf_l, 0, MAX_DELAY_SAMPLES * sizeof(float));
    if (self->buf_r) memset(self->buf_r, 0, MAX_DELAY_SAMPLES * sizeof(float));
    self->write_ptr = 0;
    self->lfo_sin = 0.0f;
    self->lfo_cos = 1.0f;
    self->lfo_norm_counter = 0;
    self->lp_state_l = 0.0f;
    self->lp_state_r = 0.0f;
}

/* Read a linearly-interpolated sample from a circular delay line. */
static inline float read_delay(const float* buf, uint32_t write_ptr, float delay_samples) {
    float read_f = (float)write_ptr - delay_samples;
    /* Delays are always positive and well below one buffer, so a single
     * wrap plus a guarded cast gives the same result as floorf(). */
    if (read_f < 0.0f) read_f += (float)MAX_DELAY_SAMPLES;
    if (read_f < 0.0f) read_f = 0.0f;
    int32_t i0 = (int32_t)read_f;   /* truncation == floor for read_f >= 0 */
    float frac = read_f - (float)i0;
    float v0 = buf[(uint32_t)i0 & BUFFER_MASK];
    float v1 = buf[(uint32_t)(i0 + 1) & BUFFER_MASK];
    return v0 + frac * (v1 - v0);
}

/* One-pole lowpass: higher alpha = brighter, lower alpha = darker/warmer. */
static inline float lowpass_one_pole(float in, float* state, float alpha) {
    *state += alpha * (in - *state);
    return *state;
}

/* Output stores are selected outside the sample loop: the pointer checks are
 * never evaluated per sample. State updates are identical in all variants. */
#define CHORUS_STORE_L(expr) do { out_l[i] = (expr); } while (0)
#define CHORUS_STORE_R(expr) do { out_r[i] = (expr); } while (0)
#define CHORUS_SKIP_L(expr) do { (void)(expr); (void)out_l; } while (0)
#define CHORUS_SKIP_R(expr) do { (void)(expr); (void)out_r; } while (0)

#define DEFINE_CHORUS_RENDER(NAME, STORE_L, STORE_R) \
static void NAME(Chorus* self, const float* in_l, const float* in_r, \
                 float* out_l, float* out_r, uint32_t n_samples, \
                 float mix, float lp_alpha, float base_delay, \
                 float mod_range, float feedback, \
                 float lfo_sin_inc, float lfo_cos_inc) { \
    uint32_t wp = self->write_ptr; \
    float s = self->lfo_sin; \
    float c = self->lfo_cos; \
    uint32_t norm_ctr = self->lfo_norm_counter; \
    for (uint32_t i = 0; i < n_samples; ++i) { \
        float l = in_l[i] + ANTI_DENORMAL; \
        float r = in_r[i] + ANTI_DENORMAL; \
        /* Rotate (sin, cos) by one sample step; the right voice simply \
         * inverts the result, keeping the original 180° phase offset. */ \
        float ns = s * lfo_cos_inc + c * lfo_sin_inc; \
        float nc = c * lfo_cos_inc - s * lfo_sin_inc; \
        s = ns; \
        c = nc; \
        if (++norm_ctr >= 4096u) { \
            float inv_norm = 1.0f / sqrtf(s * s + c * c); \
            s *= inv_norm; \
            c *= inv_norm; \
            norm_ctr = 0; \
        } \
        float norm_l = (s + 1.0f) * 0.5f; \
        float norm_r = (1.0f - s) * 0.5f; \
        float delay_l = base_delay + norm_l * mod_range; \
        float delay_r = base_delay + norm_r * mod_range; \
        float wet_l = read_delay(self->buf_l, wp, delay_l); \
        float wet_r = read_delay(self->buf_r, wp, delay_r); \
        wet_l = lowpass_one_pole(wet_l, &self->lp_state_l, lp_alpha); \
        wet_r = lowpass_one_pole(wet_r, &self->lp_state_r, lp_alpha); \
        self->buf_l[wp] = l + wet_l * feedback; \
        self->buf_r[wp] = r + wet_r * feedback; \
        STORE_L(l + wet_l * mix); \
        STORE_R(r + wet_r * mix); \
        wp = (wp + 1u) & BUFFER_MASK; \
    } \
    self->write_ptr = wp; \
    self->lfo_sin = s; \
    self->lfo_cos = c; \
    self->lfo_norm_counter = norm_ctr; \
}

DEFINE_CHORUS_RENDER(render_both,   CHORUS_STORE_L, CHORUS_STORE_R)
DEFINE_CHORUS_RENDER(render_left,   CHORUS_STORE_L, CHORUS_SKIP_R)
DEFINE_CHORUS_RENDER(render_right,  CHORUS_SKIP_L,  CHORUS_STORE_R)
DEFINE_CHORUS_RENDER(render_neither, CHORUS_SKIP_L, CHORUS_SKIP_R)

static void run(LV2_Handle instance, uint32_t n_samples) {
    Chorus* self = (Chorus*)instance;
    const float sr = (float)self->sample_rate;

    /* ---- Rate: log sweep 0.03 Hz -> 8 Hz ---- */
    float rate_knob = *self->rate;
    float rate_hz = 0.03f * powf(8.0f / 0.03f, rate_knob);
    float phase_inc = (float)(2.0 * M_PI * rate_hz / self->sample_rate);
    float lfo_sin_inc = sinf(phase_inc);
    float lfo_cos_inc = cosf(phase_inc);

    float depth = *self->depth;
    float mix = *self->mix;
    float feedback = *self->feedback;

    /* Depth compensation: at higher rates tame the max width so it stays
       usable and doesn't turn into pitch warble. */
    float depth_comp = 1.0f / (1.0f + (rate_hz * 0.15f));
    float mod_range = 0.006f * sr * depth * depth_comp; /* up to ~6 ms */

    /* Base delay ~ 10 ms (analog chorus territory). */
    float base_delay = 0.010f * sr;

    /* ---- Warmth: high-cut on the wet signal (higher = darker/warmer) ---- */
    /* one-pole alpha 0.90 (bright) -> 0.50 (warm) */
    float lp_alpha = 0.90f - (*self->warmth) * 0.40f;

    const float* in_l = self->in_l;
    const float* in_r = self->in_r ? self->in_r : self->in_l;
    float* out_l = self->out_l;
    float* out_r = self->out_r;

    if (out_l && out_r) {
        render_both(self, in_l, in_r, out_l, out_r, n_samples, mix,
                    lp_alpha, base_delay, mod_range, feedback,
                    lfo_sin_inc, lfo_cos_inc);
    } else if (out_l) {
        render_left(self, in_l, in_r, out_l, NULL, n_samples, mix,
                    lp_alpha, base_delay, mod_range, feedback,
                    lfo_sin_inc, lfo_cos_inc);
    } else if (out_r) {
        render_right(self, in_l, in_r, NULL, out_r, n_samples, mix,
                     lp_alpha, base_delay, mod_range, feedback,
                     lfo_sin_inc, lfo_cos_inc);
    } else {
        render_neither(self, in_l, in_r, NULL, NULL, n_samples, mix,
                       lp_alpha, base_delay, mod_range, feedback,
                       lfo_sin_inc, lfo_cos_inc);
    }
}

static void cleanup(LV2_Handle instance) {
    Chorus* self = (Chorus*)instance;
    if (!self) return;
    free(self->buf_l);
    free(self->buf_r);
    free(self);
}

static const LV2_Descriptor descriptor = {
    .URI = "https://grumpydog.dev/plugins/chorus",
    .instantiate = instantiate,
    .connect_port = connect_port,
    .activate = activate,
    .run = run,
    .deactivate = NULL,
    .cleanup = cleanup,
    .extension_data = NULL
};

LV2_SYMBOL_EXPORT const LV2_Descriptor* lv2_descriptor(uint32_t index) {
    return (index == 0) ? &descriptor : NULL;
}
