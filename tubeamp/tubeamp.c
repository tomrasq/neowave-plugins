#include <lv2/core/lv2.h>
#include <math.h>
#include <stdlib.h>

#define ANTI_DENORMAL 1e-15f

typedef struct {
    float* input;
    float* output;
    float* gain;
    float* volume;

    // Memory for our Input Capacitor (High-Pass Filter)
    float last_input;
    float last_output;

    float hp_state;     // Pre-emphasis memory
    float lp_state;     // Miller Effect memory

    // Memory for the Cathode Bias (The "Sponginess")
    float cathode_charge;
} GrumpyTubeamp;

static LV2_Handle instantiate(const LV2_Descriptor* desc, double rate, const char* path, const LV2_Feature* const* features) {
    GrumpyTubeamp* self = (GrumpyTubeamp*)calloc(1, sizeof(GrumpyTubeamp));

    // self->gain = ;
    // self->volume = volume;
    return (LV2_Handle)self;
}

static void connect_port(LV2_Handle instance, uint32_t port, void* data) {
    GrumpyTubeamp* self = (GrumpyTubeamp*)instance;
    switch (port) {
        case 0: self->input  = (float*)data; break;
        case 1: self->output = (float*)data; break;
        case 2: self->gain   = (float*)data; break;
        case 3: self->volume = (float*)data; break;
    }
}

// --- 1. PRE-EMPHASIS (High-Pass) ---
static inline float apply_pre_emphasis(GrumpyTubeamp* self, float x) {
    const float alpha = 0.99f;
    // Standard high-pass: y[n] = alpha * (y[n-1] + x[n] - x[n-1])
    float y = alpha * (self->hp_state + x - self->last_input);
    self->hp_state = y;
    self->last_input = x;
    return y;
}

// --- 2. TUBE COMPRESSION (Asymmetric) ---
static inline float fast_tanh(float x) {
    float x2 = x * x;
    return x * (27.0f + x2) / (27.0f + 9.0f * x2);
}

static inline float apply_miller_filter(GrumpyTubeamp* self, float x) {
    // A simple 1-pole LPF at approx 5kHz-8kHz helps remove the "nasal" buzz
    const float alpha = 0.64f; 
    float y = (alpha * x) + ((1.0f - alpha) * self->lp_state);
    self->lp_state = y;
    return y;
}

/*
static inline float apply_tube_stage(GrumpyTubeamp* self, float x, float gain) {
    float drive = (x * gain) - self->cathode_charge;
    
    // Asymmetric shaping
    float out;
    if (drive > 0.0f) {
        out = fast_tanh(drive);
    } else {
        out = 0.8f * fast_tanh(drive / 0.8f);
    }

    // Dynamic Bias Update (Cathode Charge)
    const float bias_speed = 0.001f;
    self->cathode_charge += bias_speed * (out - self->cathode_charge);
    
    return out;
} */

static inline float apply_tube_stage(GrumpyTubeamp* self, float x, float gain) {
    // 1. Calculate the input with the current bias offset
    float drive = (x * gain) - (self->cathode_charge * 0.5f); // Scale effect
    
    // 2. Asymmetric saturation (using your fast_tanh)
    float out;
    if (drive > 0.0f) {
        out = fast_tanh(drive);
    } else {
        // More aggressive "squish" on the bottom half
        out = 0.6f * fast_tanh(drive / 0.6f); 
    }

    // Nonlinear Bias Update (Dual-rate integrator)
    // Real tubes charge faster than they discharge
    float target = out * 0.5f; 
    float delta = target - self->cathode_charge;
    float rate = (delta > 0) ? 0.005f : 0.0005f; // Faster charge, slower leak

    self->cathode_charge += rate * delta;
    
    return out - (self->cathode_charge * 0.2f); // "Leak" some DC back out
}

static void run(LV2_Handle instance, uint32_t n_samples) {
    GrumpyTubeamp* self = (GrumpyTubeamp*)instance;
    float gain_val = *self->gain;
    float volume_val = *self->volume;

    for (uint32_t i = 0; i < n_samples; ++i) {
        // Anti-denormal protection
        float x = self->input[i] + ANTI_DENORMAL;

        // Step A: Pre-Emphasis Capacitor
        float filtered = apply_pre_emphasis(self, x);

        // Stage 1: Pre-amp crunch
        float s1 = apply_tube_stage(self, filtered * 2, (gain_val * gain_val * 2.0f));
        // Stage 2: Power-amp warmth (add the Miller filter here)
        float s2 = apply_tube_stage(self, apply_miller_filter(self, s1), gain_val * 2.0f);

        self->output[i] = s2 * volume_val * 5;
    }
}

static void cleanup(LV2_Handle instance) {
    free(instance);
}

static const LV2_Descriptor descriptor = {
    .URI = "https://grumpydog.dev/plugins/tubeamp",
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
