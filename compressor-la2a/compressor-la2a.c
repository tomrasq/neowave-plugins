#include <lv2/core/lv2.h>
#include <math.h>
#include <stdlib.h>

#define ANTI_DENORMAL 1e-15f

// Using an enum makes it impossible to mix up port indices
typedef enum {
    PORT_IN         = 0,
    PORT_OUT        = 1,
    PORT_ATTACK     = 2,
    PORT_PEAK       = 3,
    PORT_DRIVE      = 4,
    PORT_GAIN       = 5,
    PORT_TIME_CONST = 6
} PortIndex;

typedef struct {
    // Port pointers
    const float* in_buf;
    float* out_buf;
    const float* attack;
    const float* peak_red;
    const float* drive;
    const float* gain;
    const float* time_const;

    // Memory (The T4 Cell state)
    float  envelope;
    double sample_rate;

    // Memory for the Cathode Bias (The "Sponginess")
    float cathode_charge;
} GrumpyLA2A;

static inline float fast_tanh(float x) {
    float x2 = x * x;
    return x * (27.0f + x2) / (27.0f + 9.0f * x2);
}

static inline float apply_tube_stage(GrumpyLA2A* self, float x, float drive_val) {
    // Increase drive scaling: 1.0 to 20.0x gain to ensure saturation is audible
    float internal_gain = 1.0f + (drive_val * 19.0f);
    float drive_in = (x * internal_gain) - (self->cathode_charge * 0.5f);

    float out;
    // Use the fast_tanh for smooth curvature
    if (drive_in > 0.0f) {
        out = fast_tanh(drive_in);
    } else {
        // Asymmetric squish for the bottom half of the wave
        out = 0.6f * fast_tanh(drive_in / 0.6f);
    }

    // Update cathode bias memory
    float target = out * 0.4f;
    float delta = target - self->cathode_charge;
    float rate = (delta > 0) ? 0.005f : 0.0005f;
    self->cathode_charge += rate * delta;

    // Return the saturated signal, backed off slightly to prevent internal clipping
    return (out - (self->cathode_charge * 0.2f));
}

static LV2_Handle instantiate(const LV2_Descriptor* desc, double rate,
        const char* path, const LV2_Feature* const* features) {
    GrumpyLA2A* self = (GrumpyLA2A*)calloc(1, sizeof(GrumpyLA2A));
    if (!self) return NULL;
    self->sample_rate = rate;
    self->envelope = 0.0f;
    return (LV2_Handle)self;
}

static void connect_port(LV2_Handle instance, uint32_t port, void* data) {
    GrumpyLA2A* self = (GrumpyLA2A*)instance;
    switch ((PortIndex)port) {
        case PORT_IN:         self->in_buf     = (const float*)data; break;
        case PORT_OUT:        self->out_buf    = (float*)data;       break;
        case PORT_ATTACK:     self->attack     = (const float*)data; break;
        case PORT_PEAK:       self->peak_red   = (const float*)data; break;
        case PORT_DRIVE:      self->drive      = (const float*)data; break;
        case PORT_GAIN:       self->gain       = (const float*)data; break;
        case PORT_TIME_CONST: self->time_const = (const float*)data; break;
    }
}

static void run(LV2_Handle instance, uint32_t n_samples) {
    GrumpyLA2A* self = (GrumpyLA2A*)instance;

    float peak_ctrl = *self->peak_red;
    float makeup    = *self->gain * 10.0f;
    float drive_amt = *self->drive;

    // 1. NON-LINEAR TIME CONSTANTS
    float att_ms = *self->attack;
    float base_att = expf(-1.0f / (self->sample_rate * (att_ms / 1000.0f)));

    // Base release (around 100ms)
    float base_rel = expf(-1.0f / (self->sample_rate * 0.1f));

    for (uint32_t i = 0; i < n_samples; ++i) {
        float in = self->in_buf[i];
        float abs_in = fabsf(in);

        // 2. THE OPTICAL ENVELOPE (Inertia Logic)
        if (abs_in > self->envelope) {
            // As the gap (delta) increases, the attack slows down slightly
            // This mimics the 'warm up' of the EL panel
            float delta = abs_in - self->envelope;
            float inertia = 1.0f / (1.0f + (delta * 2.0f));
            float active_att = base_att + (1.0f - base_att) * (1.0f - inertia);

            self->envelope = active_att * self->envelope + (1.0f - active_att) * abs_in;
        } else {
            // DUAL-STAGE RELEASE
            // If the envelope is high, use base release.
            // As it drops, slow down the release (memory effect)
            float release_modifier = (self->envelope > 0.15f) ? 1.0f : 0.5f;
            float active_rel = powf(base_rel, release_modifier);

            self->envelope = active_rel * self->envelope + (1.0f - active_rel) * abs_in;
        }

        // 3. LOGARITHMIC REDUCTION WITH SOFT KNEE
        float reduction = 1.0f;
        if (self->envelope > 0.00001f) {
            float env_db = 20.0f * log10f(self->envelope);
            float threshold_db = -40.0f * peak_ctrl;

            if (env_db > threshold_db) {
                // Soft Knee: The ratio increases the further we go over threshold
                float over_db = env_db - threshold_db;
                float dynamic_ratio = 2.0f + (peak_ctrl * 18.0f); // Ratio 2:1 to 20:1
                float slope = 1.0f - (1.0f / dynamic_ratio);

                // Quadratic knee smoothing (Opto behavior)
                float reduction_db = -slope * over_db;
                reduction = powf(10.0f, reduction_db / 20.0f);
            }
        }

        // 4. SIGNAL CHAIN
        float compressed = in * reduction;
        float saturated = apply_tube_stage(self, compressed, drive_amt);
        self->out_buf[i] = saturated * makeup;

        // Anti-denormal
        if (self->envelope < 1e-15f) self->envelope = 0.0f;
    }
}

static void cleanup(LV2_Handle instance) {
    free(instance);
}

static const LV2_Descriptor descriptor = {
    .URI = "https://grumpydog.dev/plugins/compressor-la2a",
    .instantiate = instantiate,
    .connect_port = connect_port,
    .activate = NULL,
    .run = run,
    .deactivate = NULL,
    .cleanup = cleanup,
    .extension_data = NULL
};

LV2_SYMBOL_EXPORT const LV2_Descriptor* lv2_descriptor(uint32_t index) {
    return (index == 0) ? &descriptor : NULL;
}
