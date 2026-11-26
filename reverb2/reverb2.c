#include <lv2/core/lv2.h>
#include <math.h>
#include <stdlib.h>
#include <string.h>

#define MAX_DELAY_SAMPLES 192000 // 4 seconds at 48kHz

typedef struct {
    float buffer[2048];
    int write_pos;
    int size;
} Allpass;

typedef struct {
    // Audio Ports
    float* input_l;
    float* input_r;
    float* output_l;
    float* output_r;

    float* wet;
    float* dry;

    float* buffer_l;
    float* buffer_r;
    int write_pos;

    float lp_l;
    float lp_r;

    // Pre-Diffusers
    Allpass diff_l;
    Allpass diff_r;

    double sample_rate;
} ReverbLV2;

typedef struct {
    float dl;
    float dr;
} Delay;


static LV2_Handle instantiate(const LV2_Descriptor* desc, double rate, const char* path, const LV2_Feature* const* features) {
    ReverbLV2* self = (ReverbLV2*)calloc(1, sizeof(ReverbLV2));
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
    ReverbLV2* self = (ReverbLV2*)instance;
    switch (port) {
        case 0:  self->input_l   = (float*)data; break;
        case 1:  self->input_r   = (float*)data; break;
        case 2:  self->output_l  = (float*)data; break;
        case 3:  self->output_r  = (float*)data; break;
        case 4:  self->wet       = (float*)data; break;
        case 5:  self->dry       = (float*)data; break;
    }
}

static void activate(LV2_Handle instance) {
    ReverbLV2* self = (ReverbLV2*)instance;

    memset(self->buffer_l, 0, sizeof(self->buffer_l));
    memset(self->buffer_r, 0, sizeof(self->buffer_r));
    self->write_pos = 0;

    // Initialize Allpass Diffusers (~11.6ms buffer size)
    self->diff_l.size = 557;
    self->diff_r.size = 587; // Slightly offset right channel to break mono symmetry[cite: 1]
    self->diff_l.write_pos = 0;
    self->diff_r.write_pos = 0;

    memset(self->diff_l.buffer, 0, sizeof(self->diff_l.buffer));
    memset(self->diff_r.buffer, 0, sizeof(self->diff_r.buffer));
}

static void process_lowpass(ReverbLV2 *self, float dl, float dr) {
    float alpha = 0.7f;

    self->lp_l = ((1.0f - alpha) * dl) + (alpha * self->lp_l);
    self->lp_r = ((1.0f - alpha) * dr) + (alpha * self->lp_r);
}

static Delay process_reflections(LV2_Handle instance, int write_pos, float in_l, float in_r) {
    ReverbLV2 *self = (ReverbLV2*)instance;

    Delay delay = { 0.0f, 0.0f };

    float decay_factor = 0.34989f;
    float delay_base_interval = 0.4f;

    int delay_samples = (int)(delay_base_interval * (float)self->sample_rate);
    int read_pos = (self->write_pos - delay_samples + MAX_DELAY_SAMPLES) % MAX_DELAY_SAMPLES;

    float dl = self->buffer_l[read_pos];
    float dr = self->buffer_r[read_pos];

    process_lowpass(self, dl, dr);

    self->buffer_l[write_pos] = in_l + (self->lp_l * decay_factor);
    self->buffer_r[write_pos] = in_r + (self->lp_r * decay_factor);

    delay.dl = self->lp_l;
    delay.dr = self->lp_r;

    return delay;
}


static void run(LV2_Handle instance, uint32_t n_samples) {
    ReverbLV2* self = (ReverbLV2*)instance;

    float wet_gain = *self->wet;
    float dry_gain = *self->dry;

    for (uint32_t i = 0; i < n_samples; ++i) {
        float in_l = self->input_l[i];
        float in_r = self->input_r[i];

        Delay d = process_reflections(instance, self->write_pos, in_l, in_r);

        // advance write pointer
        self->write_pos = (self->write_pos + 1) % MAX_DELAY_SAMPLES;

        // output mix (Dry + Wet)
        self->output_l[i] = (in_l * dry_gain) + (d.dl * wet_gain);
        self->output_r[i] = (in_r * dry_gain) + (d.dr * wet_gain);
    }
}

static void cleanup(LV2_Handle instance) {
    free(instance);
}

static const LV2_Descriptor descriptor = {
    .URI = "https://grumpydog.dev/plugins/reverb2",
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
