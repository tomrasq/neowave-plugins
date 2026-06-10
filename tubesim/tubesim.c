#include <lv2/core/lv2.h>
#include <math.h>
#include <stdlib.h>
#include "tables.h"

#define ANTI_DENORMAL 1e-15f

typedef struct {
    float* input;
    float* output;
    float* drive;  // Port 2
    float* volume; // Port 3
    float* mode;   // Port 4 (0.0=12AT7, 1.0=EL84, 2.0=Both)
} TubeSim;

static inline float lookup(const float* table, float x) {
    // Clamp input to -1.0 to 1.0
    if (x < -1.0f) x = -1.0f;
    if (x > 1.0f) x = 1.0f;

    // Map -1.0..1.0 to 0..TABLE_SIZE-1
    float pos = (x + 1.0f) * 0.5f * (TABLE_SIZE - 1);
    int index = (int)pos;
    float frac = pos - index;

    // Linear interpolation
    if (index >= TABLE_SIZE - 1) return table[TABLE_SIZE - 1];
    return table[index] * (1.0f - frac) + table[index + 1] * frac;
}

static inline float grid_clip(float x) {
    // Hard clip the positive side only to simulate grid current
    // This is what makes a 'hot' amp feel aggressive
    if (x > 0.6f) return 0.6f + (x - 0.6f) * 0.1f; // Soft "ceiling"
    return x;
}

// Mathematical approximation of tube transfer functions
static inline float tube_12at7(float x) {
    return lookup(table_12at7, x);
}

static inline float tube_el84(float x) {
    x = grid_clip(x * 1.5f); // Pre-gain boost into the grid
    return lookup(table_el84, x);
}

static LV2_Handle instantiate(const LV2_Descriptor* desc, double rate, const char* path, const LV2_Feature* const* features) {
    return (LV2_Handle)calloc(1, sizeof(TubeSim));
}

static void connect_port(LV2_Handle instance, uint32_t port, void* data) {
    TubeSim* self = (TubeSim*)instance;
    switch (port) {
        case 0: self->input  = (float*)data; break;
        case 1: self->output = (float*)data; break;
        case 2: self->drive  = (float*)data; break;
        case 3: self->volume = (float*)data; break;
        case 4: self->mode   = (float*)data; break;
    }
}

static void run(LV2_Handle instance, uint32_t n_samples) {
    TubeSim* self = (TubeSim*)instance;
    
    float drive_val = *self->drive;
    float volume_val = *self->volume;
    int mode = (int)(*self->mode + 0.5f); // Round to nearest int

    for (uint32_t i = 0; i < n_samples; ++i) {
        float x = (self->input[i] + ANTI_DENORMAL) * drive_val;
        float y = 0.0f;

        switch (mode) {
            case 0: // 12AT7
                y = tube_12at7(x);
                break;
            case 1: // EL84
                y = tube_el84(x);
                break;
            case 2: // Pre + Post
                // Preamp stage slams into the power stage
                y = tube_12at7(x);
                y = tube_el84(y * 1.5f); // Add extra stage gain
                break;
            default:
                y = tube_12at7(x);
        }

        self->output[i] = y * volume_val;
    }
}

static void cleanup(LV2_Handle instance) {
    free(instance);
}

static const LV2_Descriptor descriptor = {
    .URI = "https://grumpydog.dev/plugins/tubesim",
    .instantiate = instantiate, 
    .connect_port = connect_port, 
    .run = run, 
    .cleanup = cleanup,
};

LV2_SYMBOL_EXPORT const LV2_Descriptor* lv2_descriptor(uint32_t index) {
    return (index == 0) ? &descriptor : NULL;
}
