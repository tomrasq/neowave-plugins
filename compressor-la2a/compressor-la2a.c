#include <lv2/core/lv2.h>
#include <math.h>
#include <stdbool.h>
#include <stdlib.h>
#include <string.h>

/*
 * Grumpy LA2A — optical-style compressor with a soft tube output stage.
 *
 * Ports:
 *   0   in_l         (audio, left input)
 *   1   out_l        (audio, left output)
 *   2   attack       (control, 1..60 ms)
 *   3   peak         (control, 0..1 peak reduction)
 *   4   drive        (control, 0..1 clean -> saturated tube)
 *   5   gain         (control, output trim, 0.5 = unity)
 *   6   time_const   (control, 1..6 optical release selection)
 *   7   in_r         (audio, right input)
 *   8   out_r        (audio, right output)
 *
 * The control indices are unchanged from the original mono version so saved
 * projects keep their knob values. The two audio channels use one linked
 * level detector so both sides receive the same gain reduction and the stereo
 * image does not shift. Saturation/cathode memory is per channel so that
 * colouring stays independent for L and R.
 */

#define ANTI_DENORMAL 1e-15f

typedef enum {
    PORT_IN_L       = 0,
    PORT_OUT_L      = 1,
    PORT_ATTACK     = 2,
    PORT_PEAK       = 3,
    PORT_DRIVE      = 4,
    PORT_GAIN       = 5,
    PORT_TIME_CONST = 6,
    PORT_IN_R       = 7,
    PORT_OUT_R      = 8,
    PORT_COUNT
} PortIndex;

typedef struct {
    /* Audio ports */
    const float* in_l;
    float* out_l;
    const float* in_r;
    float* out_r;

    /* Control ports */
    const float* attack;
    const float* peak_red;
    const float* drive;
    const float* gain;
    const float* time_const;

    /* Linked optical detector state */
    float envelope;
    double sample_rate;

    /* Per-channel cathode bias memory (the "sponginess") */
    float cathode_charge[2];
} GrumpyLA2A;

/* Optical release times selected by the Time Constant knob (ms). */
static const float RELEASE_MS[6] = { 100.0f, 140.0f, 200.0f, 280.0f, 400.0f, 600.0f };

static inline float fast_tanh(float x) {
    float x2 = x * x;
    return x * (27.0f + x2) / (27.0f + 9.0f * x2);
}

/* Asymmetric transfer curve: the bottom half is slightly softer. */
static inline float tube_curve(float x) {
    return (x > 0.0f) ? fast_tanh(x) : 0.6f * fast_tanh(x / 0.6f);
}

static void reset_state(LV2_Handle instance) {
    GrumpyLA2A* self = (GrumpyLA2A*)instance;
    if (!self) return;
    self->envelope = 0.0f;
    self->cathode_charge[0] = 0.0f;
    self->cathode_charge[1] = 0.0f;
}

static inline float apply_tube_stage(GrumpyLA2A* self, float x,
                                     float drive_val, int ch) {
    /* Drive 0 is genuinely clean: no curve, no bias memory movement. */
    if (drive_val <= 0.0f) return x;

    float internal_gain = 1.0f + drive_val * 19.0f;
    float drive_in = (x * internal_gain) - (self->cathode_charge[ch] * 0.5f);
    float saturated = tube_curve(drive_in);

    float target = saturated * 0.4f;
    float delta = target - self->cathode_charge[ch];
    float rate = (delta > 0.0f) ? 0.005f : 0.0005f;
    self->cathode_charge[ch] += rate * delta;

    saturated -= self->cathode_charge[ch] * 0.2f;

    /* Blend from the clean sample to the saturated one so the Drive knob
     * adds colour gradually instead of slamming the signal through tanh. */
    return x + (saturated - x) * drive_val;
}

/* Output trim: -12 dB .. +12 dB, with 0.5 as unity. The old fixed 10x
 * makeup could push a mastered signal straight into clipping. */
static inline float output_gain(float knob) {
    return powf(10.0f, ((knob - 0.5f) * 24.0f) / 20.0f);
}

static LV2_Handle instantiate(const LV2_Descriptor* desc, double rate,
                              const char* path, const LV2_Feature* const* features) {
    (void)desc; (void)path; (void)features;

    GrumpyLA2A* self = (GrumpyLA2A*)calloc(1, sizeof(GrumpyLA2A));
    if (!self) return NULL;
    self->sample_rate = rate;
    reset_state((LV2_Handle)self);
    return (LV2_Handle)self;
}

static void connect_port(LV2_Handle instance, uint32_t port, void* data) {
    GrumpyLA2A* self = (GrumpyLA2A*)instance;
    switch ((PortIndex)port) {
        case PORT_IN_L:       self->in_l       = (const float*)data; break;
        case PORT_OUT_L:      self->out_l      = (float*)data;       break;
        case PORT_ATTACK:     self->attack     = (const float*)data; break;
        case PORT_PEAK:       self->peak_red   = (const float*)data; break;
        case PORT_DRIVE:      self->drive      = (const float*)data; break;
        case PORT_GAIN:       self->gain       = (const float*)data; break;
        case PORT_TIME_CONST: self->time_const = (const float*)data; break;
        case PORT_IN_R:       self->in_r       = (const float*)data; break;
        case PORT_OUT_R:      self->out_r      = (float*)data;       break;
        default: break;
    }
}

static void run(LV2_Handle instance, uint32_t n_samples) {
    GrumpyLA2A* self = (GrumpyLA2A*)instance;
    if (!self) return;

    float peak_ctrl = self->peak_red ? *self->peak_red : 0.0f;
    float drive_amt = self->drive ? *self->drive : 0.0f;
    float makeup = output_gain(self->gain ? *self->gain : 0.5f);

    if (drive_amt < 0.0f) drive_amt = 0.0f;
    if (drive_amt > 1.0f) drive_amt = 1.0f;

    if (peak_ctrl < 0.0f) peak_ctrl = 0.0f;
    if (peak_ctrl > 1.0f) peak_ctrl = 1.0f;

    float att_ms = self->attack ? *self->attack : 10.0f;
    if (att_ms < 0.1f) att_ms = 0.1f;
    float base_att = expf(-1.0f / ((float)self->sample_rate * (att_ms / 1000.0f)));

    int tc = (int)lrintf(self->time_const ? *self->time_const : 1.0f);
    if (tc < 1) tc = 1;
    if (tc > 6) tc = 6;
    float base_rel = expf(-1.0f /
        ((float)self->sample_rate * (RELEASE_MS[tc - 1] / 1000.0f)));
    /* release_modifier is either 1 or 0.5: precompute both powers here
     * instead of calling powf() for every sample. */
    float rel_slow = base_rel;
    float rel_fast = sqrtf(base_rel);

    /* -40 dB * peak, converted to a linear envelope threshold once per
     * block. The envelope is linear too, so no per-sample log10f() is
     * needed: 10^(-slope*(log10(env)-threshold_db/20)) ==
     * (threshold_lin / env)^slope. */
    float threshold_lin = powf(10.0f, -2.0f * peak_ctrl);
    float dynamic_ratio = 2.0f + (peak_ctrl * 18.0f);
    float slope = 1.0f - (1.0f / dynamic_ratio);

    /* Hoist port pointers and their null checks out of the sample loop. */
    const float* in_l = self->in_l;
    const float* in_r = self->in_r;
    float* out_l = self->out_l;
    float* out_r = self->out_r;
    const bool has_in_l = in_l != NULL;
    const bool has_in_r = in_r != NULL;
    const bool has_out_l = out_l != NULL;
    const bool has_out_r = out_r != NULL;

    for (uint32_t i = 0; i < n_samples; ++i) {
        float l = has_in_l ? in_l[i] : 0.0f;
        float r = has_in_r ? in_r[i] : l;

        /* One linked detector for both channels. max() avoids losing a
         * hard-panned signal and keeps L/R gain reduction identical. */
        float abs_l = fabsf(l);
        float abs_r = fabsf(r);
        float detector = (abs_l > abs_r ? abs_l : abs_r) + ANTI_DENORMAL;

        if (detector > self->envelope) {
            float delta = detector - self->envelope;
            float inertia = 1.0f / (1.0f + (delta * 2.0f));
            float active_att = base_att + (1.0f - base_att) * (1.0f - inertia);
            self->envelope = active_att * self->envelope + (1.0f - active_att) * detector;
        } else {
            float active_rel = (self->envelope > 0.15f) ? rel_slow : rel_fast;
            self->envelope = active_rel * self->envelope + (1.0f - active_rel) * detector;
        }

        float reduction = 1.0f;
        if (self->envelope > threshold_lin) {
            reduction = powf(threshold_lin / self->envelope, slope);
        }

        float compressed_l = l * reduction;
        float compressed_r = r * reduction;

        float wet_l = apply_tube_stage(self, compressed_l, drive_amt, 0);
        float wet_r = apply_tube_stage(self, compressed_r, drive_amt, 1);

        if (has_out_l) out_l[i] = wet_l * makeup;
        if (has_out_r) out_r[i] = wet_r * makeup;

        if (self->envelope < ANTI_DENORMAL) self->envelope = 0.0f;
    }
}

static void cleanup(LV2_Handle instance) {
    free(instance);
}

static const LV2_Descriptor descriptor = {
    .URI = "https://grumpydog.dev/plugins/compressor-la2a",
    .instantiate = instantiate,
    .connect_port = connect_port,
    .activate = reset_state,
    .run = run,
    .deactivate = NULL,
    .cleanup = cleanup,
    .extension_data = NULL
};

LV2_SYMBOL_EXPORT const LV2_Descriptor* lv2_descriptor(uint32_t index) {
    return (index == 0) ? &descriptor : NULL;
}
