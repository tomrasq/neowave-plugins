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

    /* LFO phase (R voice is 180° out of phase) */
    float lfo_phase;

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
    self->lfo_phase = 0.0f;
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
    self->lfo_phase = 0.0f;
    self->lp_state_l = 0.0f;
    self->lp_state_r = 0.0f;
}

/* Read a linearly-interpolated sample from a circular delay line. */
static inline float read_delay(const float* buf, uint32_t write_ptr, float delay_samples) {
    float read_f = (float)write_ptr - delay_samples;
    int32_t i0 = (int32_t)floorf(read_f);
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

static void run(LV2_Handle instance, uint32_t n_samples) {
    Chorus* self = (Chorus*)instance;
    const float sr = (float)self->sample_rate;

    /* ---- Rate: log sweep 0.03 Hz -> 8 Hz ---- */
    float rate_knob = *self->rate;
    float rate_hz = 0.03f * powf(8.0f / 0.03f, rate_knob);
    float phase_inc = (float)(2.0 * M_PI * rate_hz / self->sample_rate);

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

    for (uint32_t i = 0; i < n_samples; ++i) {
        float l = in_l[i] + ANTI_DENORMAL;
        float r = in_r[i] + ANTI_DENORMAL;

        /* LFO: right voice is 180° out of phase -> rich chorus character */
        float lfo = sinf(self->lfo_phase);
        float norm_l = (lfo + 1.0f) * 0.5f;
        float norm_r = (1.0f - lfo) * 0.5f; /* inverted */

        float delay_l = base_delay + norm_l * mod_range;
        float delay_r = base_delay + norm_r * mod_range;

        float wet_l = read_delay(self->buf_l, self->write_ptr, delay_l);
        float wet_r = read_delay(self->buf_r, self->write_ptr, delay_r);

        /* Warmth / high-cut so it stays clean and smooth, not harsh. */
        wet_l = lowpass_one_pole(wet_l, &self->lp_state_l, lp_alpha);
        wet_r = lowpass_one_pole(wet_r, &self->lp_state_r, lp_alpha);

        /* Subtle regeneration for vintage body (kept low to stay clean). */
        float write_l = l + wet_l * feedback;
        float write_r = r + wet_r * feedback;

        self->buf_l[self->write_ptr] = write_l;
        self->buf_r[self->write_ptr] = write_r;

        /* True stereo output: each side keeps its own modulated voice. */
        if (out_l) out_l[i] = l + wet_l * mix;
        if (out_r) out_r[i] = r + wet_r * mix;

        self->write_ptr = (self->write_ptr + 1) & BUFFER_MASK;
        self->lfo_phase += phase_inc;
        if (self->lfo_phase > (float)(2.0 * M_PI)) {
            self->lfo_phase -= (float)(2.0 * M_PI);
        }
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
