#include <lv2/core/lv2.h>
#include <math.h>
#include <stdlib.h>
#include <string.h>

#define MAX_DELAY_SAMPLES 192000 // 4 seconds at 48kHz

typedef struct {
    // Audio Ports
    float* input_l;
    float* input_r;
    float* output_l;
    float* output_r;

    float* time;
    float* feedback;
    float* wet;
    float* dry;

    float* buffer_l;
    float* buffer_r;

    float dl;
    float dr;

    int bufferIndex;
    int bufferLength;

    double sample_rate;
} Delay;

static LV2_Handle instantiate(const LV2_Descriptor* desc, double rate, const char* path, const LV2_Feature* const* features) {
    Delay* self = (Delay*)calloc(1, sizeof(Delay));
    self->sample_rate = rate;

    // Dynamically allocate delay buffers
    self->buffer_l = (float*)calloc(MAX_DELAY_SAMPLES, sizeof(float));
    self->buffer_r = (float*)calloc(MAX_DELAY_SAMPLES, sizeof(float));

    if (!self->buffer_l || !self->buffer_r) {
        free(self->buffer_l);
        free(self->buffer_r);
        free(self);
        return NULL;
    }

    return (LV2_Handle)self;
}

static void connect_port(LV2_Handle instance, uint32_t port, void* data) {
    Delay* self = (Delay*)instance;
    switch (port) {
        case 0:  self->input_l   = (float*)data; break;
        case 1:  self->input_r   = (float*)data; break;
        case 2:  self->output_l  = (float*)data; break;
        case 3:  self->output_r  = (float*)data; break;
        case 4:  self->time      = (float*)data; break;
        case 5:  self->feedback  = (float*)data; break;
        case 6:  self->wet       = (float*)data; break;
    }
}

static void activate(LV2_Handle instance) {
    Delay* self = (Delay*)instance;

    // Reset buffer contents to zero using full allocated size
    memset(self->buffer_l, 0, MAX_DELAY_SAMPLES * sizeof(float));
    memset(self->buffer_r, 0, MAX_DELAY_SAMPLES * sizeof(float));

	self->bufferLength = 24000;
    self->bufferIndex = 0;
}

static Delay* process_delay(LV2_Handle instance, float in_l, float in_r) {
    Delay *s = (Delay*)instance;

    int delay_samples = (int)(s->bufferLength * (*s->time * 1.5));
    if (delay_samples < 1) delay_samples = 1;

    float feedback = (*s->feedback * 0.8);

    // Read the old delayed sample from the current head position
    s->dl = s->buffer_l[s->bufferIndex];
    s->dr = s->buffer_r[s->bufferIndex];

    // Write new input + feedback into the buffer at the current position
    s->buffer_l[s->bufferIndex] = in_l + (s->dl * feedback);
    s->buffer_r[s->bufferIndex] = in_r + (s->dr * feedback);

    // Advance the single index pointer
    s->bufferIndex = (s->bufferIndex + 1) % delay_samples;

    return s;
}

static void run(LV2_Handle instance, uint32_t n_samples) {
    Delay* self = (Delay*)instance;

    float wet_gain = *self->wet / 3;

    for (uint32_t i = 0; i < n_samples; ++i) {
        float in_l = self->input_l[i];
        float in_r = self->input_r[i];

        // Fetch processed delayed sample
        Delay *d = process_delay(instance, in_l, in_r);

        // Output = 100% Dry + Scaled Wet
        self->output_l[i] = in_l + (d->dl * wet_gain);
        self->output_r[i] = in_r + (d->dr * wet_gain);
    }
}

static void cleanup(LV2_Handle instance) {
    free(instance);
}

static const LV2_Descriptor descriptor = {
    .URI = "https://grumpydog.dev/plugins/delay",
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
