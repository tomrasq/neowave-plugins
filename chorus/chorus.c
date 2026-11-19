#include <lv2/core/lv2.h>
#include <math.h>
#include <stdlib.h>
#include <string.h>

#define MAX_DELAY_SAMPLES 4096 
#define ANTI_DENORMAL 1e-15f

typedef struct {
    float* input;
    float* output;
    float* rate_knob;  // Port 2
    float* mix;        // Port 3
    float* depth;      // Port 4
    
    float* buffer;
    uint32_t buffer_mask;
    uint32_t write_ptr;
    
    float lfo_phase;
    float hp_state;    // For the "Pristine" high-pass filter
    double sample_rate;
} GrumpyChorus;

static LV2_Handle instantiate(const LV2_Descriptor* desc, double rate, const char* path, const LV2_Feature* const* features) {
    GrumpyChorus* self = (GrumpyChorus*)calloc(1, sizeof(GrumpyChorus));
    self->sample_rate = rate;
    self->buffer_mask = MAX_DELAY_SAMPLES - 1;
    self->buffer = (float*)calloc(MAX_DELAY_SAMPLES, sizeof(float));
    return (LV2_Handle)self;
}

static void connect_port(LV2_Handle instance, uint32_t port, void* data) {
    GrumpyChorus* self = (GrumpyChorus*)instance;
    switch (port) {
        case 0: self->input     = (float*)data; break;
        case 1: self->output    = (float*)data; break;
        case 2: self->rate_knob = (float*)data; break;
        case 3: self->mix       = (float*)data; break;
        case 4: self->depth     = (float*)data; break;
    }
}

/* Clear the delay line and filter memory on transport restart so a stopped
 * chorus cannot resume with audio from before the stop. */
static void activate(LV2_Handle instance) {
    GrumpyChorus* self = (GrumpyChorus*)instance;
    if (!self) return;
    if (self->buffer) memset(self->buffer, 0, MAX_DELAY_SAMPLES * sizeof(float));
    self->write_ptr = 0;
    self->lfo_phase = 0.0f;
    self->hp_state = 0.0f;
}

static void run(LV2_Handle instance, uint32_t n_samples) {
    GrumpyChorus* self = (GrumpyChorus*)instance;
    
    // 1. IMPROVED RATE TAPER: Maps 0.0-1.0 to a log-scale 0.1Hz-8.0Hz
    // This makes the first half of the knob much more precise.
    float knob = *self->rate_knob;
    float rate_hz = 0.1f + (knob * knob * 9.9f); 

    float mix = *self->mix;
    float depth = *self->depth;

    float phase_inc = (float)(2.0 * M_PI * rate_hz / self->sample_rate);
    float base_delay = 0.015f * (float)self->sample_rate; // 15ms base
    
    // 2. DEPTH COMPENSATION: At higher rates, we subtly reduce the max width 
    // to prevent that "unusable" pitch warble.
    float depth_comp = 1.0f / (1.0f + (rate_hz * 0.2f));
    float modulation_range = 0.005f * (float)self->sample_rate * depth * depth_comp;

    // Filter coeff for "Pristine" tone (High Pass around 150Hz)
    float hp_alpha = 0.1f; 

    for (uint32_t i = 0; i < n_samples; ++i) {
        float in = self->input[i] + ANTI_DENORMAL;
        self->buffer[self->write_ptr] = in;

        float lfo = (sinf(self->lfo_phase) + 1.0f) * 0.5f;
        float current_delay = base_delay + (lfo * modulation_range);
        
        float read_ptr = (float)self->write_ptr - current_delay;
        int32_t i_read0 = (int32_t)floorf(read_ptr);
        float frac = read_ptr - (float)i_read0;
        
        float v0 = self->buffer[i_read0 & self->buffer_mask];
        float v1 = self->buffer[(i_read0 + 1) & self->buffer_mask];
        float delayed_sample = v0 + frac * (v1 - v0);

        // 3. HIGH PASS FILTER (Wet Signal Only)
        // This removes low-end "thump" for a clearer, more treble-focused sound.
        self->hp_state += hp_alpha * (delayed_sample - self->hp_state);
        float pristine_wet = delayed_sample - self->hp_state;

        // Traditional Chorus Mix (Dry + Wet)
        self->output[i] = in + (pristine_wet * mix * 0.5f);

        self->write_ptr = (self->write_ptr + 1) & self->buffer_mask;
        self->lfo_phase += phase_inc;
        if (self->lfo_phase > (float)(2.0 * M_PI)) self->lfo_phase -= (float)(2.0 * M_PI);
    }
}

static void cleanup(LV2_Handle instance) {
    GrumpyChorus* self = (GrumpyChorus*)instance;
    free(self->buffer);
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
