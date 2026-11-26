#include <lv2/core/lv2.h>
#include <math.h>
#include <stdbool.h>
#include <stdlib.h>

#ifndef M_PI
#    define M_PI 3.14159265358979323846
#endif

#define NUM_BANDS 12
#define BAND_Q 1.0f                       /* peaking width used by the original */
#define BUTTERWORTH_Q 0.7071067811865476f /* 12 dB/oct HP/LP, maximally flat */
#define SMOOTH_SECONDS 0.02f
#define SNAP_DB 1e-4f
#define SNAP_HZ 1e-3f
#define ANTI_DENORMAL 1e-20f
/* 10^(dB/40) = 2^(dB * log2(10)/40) */
#define DB_TO_A_SCALE 0.083048201f

typedef struct {
    float b0, b1, b2, a1, a2;
    float z1, z2;
} Biquad;

typedef struct {
    float* input;
    float* output;
    float* band_knobs[NUM_BANDS]; /* dB, -12..12, 0 = flat */
    float* lowpass_knob;          /* Hz */
    float* highpass_knob;         /* Hz */

    Biquad bands[NUM_BANDS];
    Biquad highpass;
    Biquad lowpass;

    /* Fixed peaking-band frequencies/Q: cos(w0) and alpha never change. */
    float band_cos[NUM_BANDS];
    float band_alpha[NUM_BANDS];

    /* Smoothed controls. */
    float band_db[NUM_BANDS];
    float lp_hz;
    float hp_hz;
    bool coeffs_valid;

    double sample_rate;
} GrumpyEqualizer;

/* Log-spaced fixed centre frequencies, 31.25 Hz to 16 kHz. */
static const float band_freqs[NUM_BANDS] = {
    31.25f, 55.0f, 97.0f, 171.0f, 302.0f, 532.0f,
    938.0f, 1654.0f, 2916.0f, 5142.0f, 9065.0f, 16000.0f
};

static inline float clampf(float x, float lo, float hi) {
    return (x < lo) ? lo : ((x > hi) ? hi : x);
}

static inline float biquad_run(Biquad* f, float x) {
    float y = f->b0 * x + f->z1;
    f->z1 = f->b1 * x + f->z2 - f->a1 * y;
    f->z2 = f->b2 * x - f->a2 * y;
    if (fabsf(f->z1) < ANTI_DENORMAL) f->z1 = 0.0f;
    if (fabsf(f->z2) < ANTI_DENORMAL) f->z2 = 0.0f;
    if (fabsf(y) < ANTI_DENORMAL) y = 0.0f;
    return y;
}

static void biquad_clear(Biquad* f) {
    f->z1 = 0.0f;
    f->z2 = 0.0f;
}

/* RBJ cookbook peaking EQ. gain_db is symmetric around 0 dB. */
static void set_peaking(Biquad* f, float gain_db, float cos_w0, float alpha) {
    const float A = exp2f(gain_db * DB_TO_A_SCALE);
    const float a0 = 1.0f + alpha / A;
    f->b0 = (1.0f + alpha * A) / a0;
    f->b1 = (-2.0f * cos_w0) / a0;
    f->b2 = (1.0f - alpha * A) / a0;
    f->a1 = (-2.0f * cos_w0) / a0;
    f->a2 = (1.0f - alpha / A) / a0;
}

/* RBJ Butterworth lowpass / highpass, 12 dB/oct. */
static void set_lowpass(Biquad* f, float fc, float sr) {
    fc = clampf(fc, 20.0f, 0.49f * sr);
    const float w0 = 2.0f * (float)M_PI * fc / sr;
    const float c = cosf(w0);
    const float alpha = sinf(w0) / (2.0f * BUTTERWORTH_Q);
    const float a0 = 1.0f + alpha;
    f->b0 = ((1.0f - c) * 0.5f) / a0;
    f->b1 = (1.0f - c) / a0;
    f->b2 = f->b0;
    f->a1 = (-2.0f * c) / a0;
    f->a2 = (1.0f - alpha) / a0;
}

static void set_highpass(Biquad* f, float fc, float sr) {
    fc = clampf(fc, 20.0f, 0.49f * sr);
    const float w0 = 2.0f * (float)M_PI * fc / sr;
    const float c = cosf(w0);
    const float alpha = sinf(w0) / (2.0f * BUTTERWORTH_Q);
    const float a0 = 1.0f + alpha;
    f->b0 = ((1.0f + c) * 0.5f) / a0;
    f->b1 = -(1.0f + c) / a0;
    f->b2 = f->b0;
    f->a1 = (-2.0f * c) / a0;
    f->a2 = (1.0f - alpha) / a0;
}

static LV2_Handle instantiate(const LV2_Descriptor* desc, double rate,
                              const char* path, const LV2_Feature* const* features) {
    (void)desc; (void)path; (void)features;

    GrumpyEqualizer* self = (GrumpyEqualizer*)calloc(1, sizeof(GrumpyEqualizer));
    if (!self) return NULL;

    self->sample_rate = (rate > 1000.0) ? rate : 44100.0;
    const float sr = (float)self->sample_rate;

    for (int i = 0; i < NUM_BANDS; ++i) {
        self->band_db[i] = 0.0f;
        const float w0 = 2.0f * (float)M_PI * band_freqs[i] / sr;
        self->band_cos[i] = cosf(w0);
        self->band_alpha[i] = sinf(w0) / (2.0f * BAND_Q);
    }
    self->lp_hz = 20000.0f;
    self->hp_hz = 20.0f;
    self->coeffs_valid = false;
    return (LV2_Handle)self;
}

static void connect_port(LV2_Handle instance, uint32_t port, void* data) {
    GrumpyEqualizer* self = (GrumpyEqualizer*)instance;
    if (port == 0) {
        self->input = (float*)data;
    } else if (port == 1) {
        self->output = (float*)data;
    } else if (port >= 2 && port <= 13) {
        self->band_knobs[port - 2] = (float*)data;
    } else if (port == 14) {
        self->lowpass_knob = (float*)data;
    } else if (port == 15) {
        self->highpass_knob = (float*)data;
    }
}

/* Snap to the connected controls on activate so loading a project does not
 * glide from the defaults, and clear all filter history. */
static void activate(LV2_Handle instance) {
    GrumpyEqualizer* self = (GrumpyEqualizer*)instance;
    if (!self) return;

    for (int i = 0; i < NUM_BANDS; ++i) {
        self->band_db[i] = self->band_knobs[i]
                         ? clampf(*self->band_knobs[i], -12.0f, 12.0f)
                         : 0.0f;
        biquad_clear(&self->bands[i]);
    }

    const float sr = (float)self->sample_rate;
    self->lp_hz = self->lowpass_knob
                ? clampf(*self->lowpass_knob, 20.0f, 0.49f * sr)
                : fminf(20000.0f, 0.49f * sr);
    self->hp_hz = self->highpass_knob
                ? clampf(*self->highpass_knob, 20.0f, 0.49f * sr)
                : 20.0f;
    biquad_clear(&self->highpass);
    biquad_clear(&self->lowpass);
    self->coeffs_valid = false;
}

static void run(LV2_Handle instance, uint32_t n_samples) {
    GrumpyEqualizer* self = (GrumpyEqualizer*)instance;
    if (!self || !self->input || !self->output || n_samples == 0) return;

    const float sr = (float)self->sample_rate;
    const float smooth = 1.0f - expf(-(float)n_samples / (SMOOTH_SECONDS * sr));

    bool changed = !self->coeffs_valid;
    for (int i = 0; i < NUM_BANDS; ++i) {
        const float target = self->band_knobs[i]
                           ? clampf(*self->band_knobs[i], -12.0f, 12.0f)
                           : 0.0f;
        const float delta = target - self->band_db[i];
        if (fabsf(delta) < SNAP_DB) {
            self->band_db[i] = target;
        } else {
            self->band_db[i] += smooth * delta;
            changed = true;
        }
    }

    const float lp_target = self->lowpass_knob
                          ? clampf(*self->lowpass_knob, 20.0f, 0.49f * sr)
                          : fminf(20000.0f, 0.49f * sr);
    const float hp_target = self->highpass_knob
                          ? clampf(*self->highpass_knob, 20.0f, 0.49f * sr)
                          : 20.0f;

    const float lp_delta = lp_target - self->lp_hz;
    if (fabsf(lp_delta) < SNAP_HZ) {
        self->lp_hz = lp_target;
    } else {
        self->lp_hz += smooth * lp_delta;
        changed = true;
    }

    const float hp_delta = hp_target - self->hp_hz;
    if (fabsf(hp_delta) < SNAP_HZ) {
        self->hp_hz = hp_target;
    } else {
        self->hp_hz += smooth * hp_delta;
        changed = true;
    }

    if (changed) {
        for (int i = 0; i < NUM_BANDS; ++i) {
            set_peaking(&self->bands[i], self->band_db[i],
                        self->band_cos[i], self->band_alpha[i]);
        }
        set_highpass(&self->highpass, self->hp_hz, sr);
        set_lowpass(&self->lowpass, self->lp_hz, sr);
        self->coeffs_valid = true;
    }

    const float* in = self->input;
    float* out = self->output;
    for (uint32_t i = 0; i < n_samples; ++i) {
        float y = biquad_run(&self->highpass, in[i] + ANTI_DENORMAL);
        for (int j = 0; j < NUM_BANDS; ++j) {
            y = biquad_run(&self->bands[j], y);
        }
        out[i] = biquad_run(&self->lowpass, y);
    }
}

static void cleanup(LV2_Handle instance) {
    free(instance);
}

static const LV2_Descriptor descriptor = {
    .URI = "https://grumpydog.dev/plugins/grumpy-equalizer",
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
