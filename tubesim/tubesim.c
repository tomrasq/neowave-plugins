#include <lv2/core/lv2.h>
#include <math.h>
#include <stdlib.h>

#define ANTI_DENORMAL 1e-15f

typedef struct {
    float* input;
    float* output;
    float* drive;  // Port 2
    float* volume; // Port 3
    float* mode;   // Port 4 (0.0=12AT7, 1.0=EL84, 2.0=Both)
} TubeSim;

// Mathematical approximation of tube transfer functions
static inline float tube_12at7(float x) {
    // Asymmetric soft clipper for even harmonics
    if (x > 0.0f) return 1.0f - expf(-x);
    return -0.8f * (1.0f - expf(x / 0.8f));
}

static inline float tube_el84(float x) {
    // Harder, more compressed power tube feel
    return tanhf(x * 1.2f);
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
