#include <lv2/core/lv2.h>
#include <math.h>
#include <stdlib.h>
#include <string.h>

#define ANTI_DENORMAL 1e-15f
#define NUM_DIFFUSERS 2
#define NUM_LINES 4
#define MAX_DELAY_SAMPLES 192000

static const int DIFFUSER_TUNINGS[NUM_DIFFUSERS] = {557, 883};
static const int DELAY_TUNINGS[NUM_LINES] = {2399, 2953, 3407, 3881};

typedef struct {
    float buffer[MAX_DELAY_SAMPLES];
    int write_pos;
    int size;
} Allpass;

typedef struct {
    float buffer[MAX_DELAY_SAMPLES];
    int write_pos;
    int size;
    float lp_state;
} DelayLine;

typedef struct {
    float lp_state;
    float hp_state;
} OnePoleFilter;

typedef struct {
    // Audio Ports
    float* input_l;
    float* input_r;
    float* output_l;
    float* output_r;

    // Control Ports
    float* decay;     // Port 4
    float* high_damp; // Port 5
    float* room_size; // Port 6
    float* predelay;  // Port 7
    float* wet;       // Port 8
    float* dry;       // Port 9
    float* diffusion; // Port 10
    float* low_cut;   // Port 11
    float* high_cut;  // Port 12

    // DSP Components
    Allpass diff_l[NUM_DIFFUSERS];
    Allpass diff_r[NUM_DIFFUSERS];
    DelayLine lines_l[NUM_LINES];
    DelayLine lines_r[NUM_LINES];

    // Input Filters (L/R)
    OnePoleFilter input_filter_l;
    OnePoleFilter input_filter_r;

    // Pre-delay lines
    float predelay_buf_l[MAX_DELAY_SAMPLES];
    float predelay_buf_r[MAX_DELAY_SAMPLES];
    int predelay_write_pos;

    double sample_rate;
} ReverbLV2;

static LV2_Handle instantiate(const LV2_Descriptor* desc, double rate, const char* path, const LV2_Feature* const* features) {
    ReverbLV2* self = (ReverbLV2*)calloc(1, sizeof(ReverbLV2));
    self->sample_rate = rate;
    return (LV2_Handle)self;
}

static void connect_port(LV2_Handle instance, uint32_t port, void* data) {
    ReverbLV2* self = (ReverbLV2*)instance;
    switch (port) {
        case 0:  self->input_l   = (float*)data; break;
        case 1:  self->input_r   = (float*)data; break;
        case 2:  self->output_l  = (float*)data; break;
        case 3:  self->output_r  = (float*)data; break;
        case 4:  self->decay     = (float*)data; break;
        case 5:  self->high_damp = (float*)data; break;
        case 6:  self->room_size = (float*)data; break;
        case 7:  self->predelay  = (float*)data; break;
        case 8:  self->wet       = (float*)data; break;
        case 9:  self->dry       = (float*)data; break;
        case 10: self->diffusion = (float*)data; break;
        case 11: self->low_cut   = (float*)data; break;
        case 12: self->high_cut  = (float*)data; break;
    }
}

static void activate(LV2_Handle instance) {
    ReverbLV2* self = (ReverbLV2*)instance;
    memset(self->predelay_buf_l, 0, sizeof(self->predelay_buf_l));
    memset(self->predelay_buf_r, 0, sizeof(self->predelay_buf_r));
    self->predelay_write_pos = 0;

    memset(&self->input_filter_l, 0, sizeof(OnePoleFilter));
    memset(&self->input_filter_r, 0, sizeof(OnePoleFilter));

    double sr_scale = self->sample_rate / 44100.0;

    for (int i = 0; i < NUM_DIFFUSERS; i++) {
        self->diff_l[i].size = (int)(DIFFUSER_TUNINGS[i] * sr_scale);
        self->diff_r[i].size = (int)((DIFFUSER_TUNINGS[i] + 23) * sr_scale);
        memset(self->diff_l[i].buffer, 0, sizeof(self->diff_l[i].buffer));
        memset(self->diff_r[i].buffer, 0, sizeof(self->diff_r[i].buffer));
    }

    for (int i = 0; i < NUM_LINES; i++) {
        self->lines_l[i].size = (int)(DELAY_TUNINGS[i] * sr_scale);
        self->lines_r[i].size = (int)((DELAY_TUNINGS[i] + 47) * sr_scale);
        memset(self->lines_l[i].buffer, 0, sizeof(self->lines_l[i].buffer));
        memset(self->lines_r[i].buffer, 0, sizeof(self->lines_r[i].buffer));
    }
}

static inline float process_allpass(Allpass* ap, float in, float feedback) {
    int size = ap->size;
    if (size >= MAX_DELAY_SAMPLES) size = MAX_DELAY_SAMPLES - 1;
    if (size < 1) size = 1;

    float buf_out = ap->buffer[ap->write_pos % size];
    float out = -in + buf_out;
    ap->buffer[ap->write_pos % size] = in + (buf_out * feedback) + ANTI_DENORMAL;
    ap->write_pos = (ap->write_pos + 1) % size;
    return out;
}

static inline float process_delay_line(DelayLine* dl, float in, float feedback, float damp, float room_scale) {
    int active_size = (int)(dl->size * room_scale);
    if (active_size >= MAX_DELAY_SAMPLES) active_size = MAX_DELAY_SAMPLES - 1;
    if (active_size < 16) active_size = 16;

    float out = dl->buffer[dl->write_pos % active_size];

    // Low-pass filter (High Damp) inside loop
    dl->lp_state = (out * (1.0f - damp)) + (dl->lp_state * damp);

    dl->buffer[dl->write_pos % active_size] = in + (dl->lp_state * feedback) + ANTI_DENORMAL;
    dl->write_pos = (dl->write_pos + 1) % active_size;
    return out;
}

static inline float process_input_filters(OnePoleFilter* f, float in, float hc_coeff, float lc_coeff) {
    // High Cut: Low-pass filter
    f->lp_state += hc_coeff * (in - f->lp_state);
    float lp_out = f->lp_state;

    // Low Cut: High-pass filter derived from a low-pass state
    f->hp_state += lc_coeff * (lp_out - f->hp_state);
    float hp_out = lp_out - f->hp_state;

    return hp_out;
}

static void run(LV2_Handle instance, uint32_t n_samples) {
    ReverbLV2* self = (ReverbLV2*)instance;

    float decay_val = *self->decay;
    float damp_freq = *self->high_damp;
    float predelay_ms = *self->predelay;
    float wet_gain = *self->wet;
    float dry_gain = *self->dry;
    float diff_amount = *self->diffusion;
    float low_cut_freq = *self->low_cut;
    float high_cut_freq = *self->high_cut;

    float room_scale = *self->room_size;
    if (room_scale < 0.1f) room_scale = 0.1f;

    // Feedback calculation for decay time (t60)
    float feedback = expf(-3.0f / (decay_val * (float)self->sample_rate / 1000.0f));
    if (feedback > 0.98f) feedback = 0.98f;
    if (feedback < 0.0f) feedback = 0.0f;

    // Standard 1-pole filter coefficient calculations
    float sr = (float)self->sample_rate;
    float hc_coeff = 1.0f - expf(-2.0f * (float)M_PI * high_cut_freq / sr);
    float lc_coeff = 1.0f - expf(-2.0f * (float)M_PI * low_cut_freq / sr);
    float damp = 1.0f - expf(-2.0f * (float)M_PI * damp_freq / sr);

    // Ensure bounds on coefficients
    if (hc_coeff > 1.0f) hc_coeff = 1.0f;
    if (lc_coeff > 1.0f) lc_coeff = 1.0f;
    if (damp > 1.0f) damp = 1.0f;

    int predelay_samples = (int)((predelay_ms / 1000.0f) * sr);
    if (predelay_samples >= MAX_DELAY_SAMPLES) predelay_samples = MAX_DELAY_SAMPLES - 1;
    if (predelay_samples < 0) predelay_samples = 0;

    for (uint32_t i = 0; i < n_samples; ++i) {
        float in_l = self->input_l[i];
        float in_r = self->input_r[i];

        // 1. Input High Cut & Low Cut Filtering
        float filt_l = process_input_filters(&self->input_filter_l, in_l, hc_coeff, lc_coeff);
        float filt_r = process_input_filters(&self->input_filter_r, in_r, hc_coeff, lc_coeff);

        // 2. Pre-delay
        self->predelay_buf_l[self->predelay_write_pos] = filt_l;
        self->predelay_buf_r[self->predelay_write_pos] = filt_r;

        int read_pos = (self->predelay_write_pos - predelay_samples + MAX_DELAY_SAMPLES) % MAX_DELAY_SAMPLES;
        float pd_l = self->predelay_buf_l[read_pos];
        float pd_r = self->predelay_buf_r[read_pos];

        self->predelay_write_pos = (self->predelay_write_pos + 1) % MAX_DELAY_SAMPLES;

        // 3. Diffusion Stage
        float diff_out_l = pd_l;
        float diff_out_r = pd_r;
        float diff_feedback = diff_amount * 0.7f;

        for (int j = 0; j < NUM_DIFFUSERS; j++) {
            diff_out_l = process_allpass(&self->diff_l[j], diff_out_l, diff_feedback);
            diff_out_r = process_allpass(&self->diff_r[j], diff_out_r, diff_feedback);
        }

        // 4. Interleaved Loop / Delay Lines
        float sum_l = 0.0f;
        float sum_r = 0.0f;

        for (int j = 0; j < NUM_LINES; j++) {
            sum_l += process_delay_line(&self->lines_l[j], diff_out_l, feedback, damp, room_scale);
            sum_r += process_delay_line(&self->lines_r[j], diff_out_r, feedback, damp, room_scale);
        }

        // Stereo Cross-Bleed & Mix
        float wet_l = (sum_l * 0.7f) + (sum_r * 0.3f);
        float wet_r = (sum_r * 0.7f) + (sum_l * 0.3f);

        // 5. Output Mix
        self->output_l[i] = (in_l * dry_gain) + (wet_l * wet_gain);
        self->output_r[i] = (in_r * dry_gain) + (wet_r * wet_gain);
    }
}

static void cleanup(LV2_Handle instance) {
    free(instance);
}

static const LV2_Descriptor descriptor = {
    .URI = "https://grumpydog.dev/plugins/reverb",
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
