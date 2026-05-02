#include <lv2/core/lv2.h>
#include <math.h>
#include <stdlib.h>

#define ANTI_DENORMAL 1e-15f

typedef struct {
    float* input;
    float* output;
    float* rate_knob;
    float* depth;

    float lfo_phase;
    double sample_rate;
} GrumpyTremolo;

static LV2_Handle instantiate(const LV2_Descriptor* desc, double rate, const char* path, const LV2_Feature* const* features) {
    GrumpyTremolo* self = (GrumpyTremolo*)calloc(1, sizeof(GrumpyTremolo));
    self->sample_rate = rate;
    self->lfo_phase = 0.0f;
    return (LV2_Handle)self;
}

static void connect_port(LV2_Handle instance, uint32_t port, void* data) {
    GrumpyTremolo* self = (GrumpyTremolo*)instance;
    switch (port) {
        case 0: self->input     = (float*)data; break;
        case 1: self->output    = (float*)data; break;
        case 2: self->rate_knob = (float*)data; break;
        case 3: self->depth     = (float*)data; break;
    }
}

static void run(LV2_Handle instance, uint32_t n_samples) {
    GrumpyTremolo* self = (GrumpyTremolo*)instance;

    float knob = *self->rate_knob;
    // Musical range: 0.5Hz to 15Hz
    float rate_hz = 0.5f + (knob * knob * 14.5f); 
    float depth = *self->depth;
    
    float phase_inc = (float)(2.0 * M_PI * rate_hz / self->sample_rate);

    for (uint32_t i = 0; i < n_samples; ++i) {
        float in = self->input[i] + ANTI_DENORMAL;

        // 1. Calculate LFO (Sine wave oscillating between 0.0 and 1.0)
        float lfo = (sinf(self->lfo_phase) + 1.0f) * 0.5f;

        // 2. Determine Gain
        // When depth is 1.0, gain swings from 0.0 to 1.0.
        // When depth is 0.0, gain stays at 1.0.
        float multiplier = 1.0f - (depth * lfo);

        // 3. Apply Amplitude Modulation
        self->output[i] = in * multiplier;

        // Update phase
        self->lfo_phase += phase_inc;
        if (self->lfo_phase > (float)(2.0 * M_PI)) {
            self->lfo_phase -= (float)(2.0 * M_PI);
        }
    }
}

static void cleanup(LV2_Handle instance) {
    free(instance);
}

static const LV2_Descriptor descriptor = {
    .URI = "https://grumpydog.dev/plugins/tremolo",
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
