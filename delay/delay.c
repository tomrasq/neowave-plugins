#include <lv2/core/lv2.h>
#include <math.h>
#include <stdint.h>
#include <stdlib.h>
#include <string.h>

/* Public control range: 0..1 maps to 0..1000 ms. */
#define DELAY_MAX_SECONDS 1.0f
/* Keep feedback safely below unity, even if the host sends 1.0. */
#define DELAY_MAX_FEEDBACK 0.94f
#define DELAY_DENORMAL_FLOOR 1.0e-20f
#define DELAY_TWO_PI 6.28318530717958647692f

#define DELAY_LFO_TABLE_SIZE 512
#define DELAY_LFO_TABLE_MASK (DELAY_LFO_TABLE_SIZE - 1)
#define DELAY_MIN_ORDER 17
#define DELAY_MAX_ORDER 20

typedef struct {
    /* Port 0..11, in the order declared in delay.ttl. */
    const float* in_l;
    const float* in_r;
    float* out_l;
    float* out_r;
    const float* time;
    const float* feedback;
    const float* wet;
    const float* time_r;
    const float* mode;
    const float* tone;
    const float* mod;
    const float* drive;

    float* buffer_l;
    float* buffer_r;
    uint32_t mask;
    uint32_t write_l;
    uint32_t write_r;

    float rate;

    /* Smoothed control state (delay lengths are in samples). */
    float delay_l;
    float delay_r;
    float feedback_amount;
    float filter_alpha;
    float mod_depth;
    float drive_amount;

    /* Tape-mode feedback path state. */
    float lp_l;
    float lp_r;

    /* Independent LFO phasors and wavetable. */
    float phase_l;
    float phase_r;
    float phase_step_l;
    float phase_step_r;
    float lfo_table[DELAY_LFO_TABLE_SIZE];
} Delay;

static float control_value(const float* port, float fallback, float low, float high) {
    float value = port ? *port : fallback;
    if (!isfinite(value)) {
        value = fallback;
    }
    if (value < low) {
        value = low;
    } else if (value > high) {
        value = high;
    }
    return value;
}

static inline float kill_denormals(float value) {
    return (fabsf(value) < DELAY_DENORMAL_FLOOR) ? 0.0f : value;
}

static inline float clamp_delay(float samples, uint32_t buffer_size) {
    const float maximum = (float)(buffer_size - 2);
    if (samples < 1.0f) {
        return 1.0f;
    }
    if (samples > maximum) {
        return maximum;
    }
    return samples;
}

/* Linear interpolation across two adjacent samples of a circular delay line. */
static inline float delay_read(const float* buffer, uint32_t write, float distance, uint32_t mask) {
    const uint32_t integer = (uint32_t)distance;
    const float fraction = distance - (float)integer;
    const uint32_t near = (write - integer) & mask;
    const uint32_t far = (near - 1) & mask;
    return buffer[near] + fraction * (buffer[far] - buffer[near]);
}

static inline float lfo_read(const float* table, float phase) {
    const float position = phase * (float)DELAY_LFO_TABLE_SIZE;
    const uint32_t index = (uint32_t)position & DELAY_LFO_TABLE_MASK;
    const float fraction = position - (float)(uint32_t)position;
    const float a = table[index];
    const float b = table[(index + 1) & DELAY_LFO_TABLE_MASK];
    return a + fraction * (b - a);
}

/* Unity slope at zero, smoothly compressing larger excursions. */
static inline float tape_saturate(float value, float amount) {
    if (amount <= 0.0f) {
        return value;
    }
    return value / (1.0f + 2.0f * amount * fabsf(value));
}

static LV2_Handle instantiate(const LV2_Descriptor* descriptor, double sample_rate,
                              const char* path, const LV2_Feature* const* features) {
    (void)descriptor;
    (void)path;
    (void)features;

    Delay* self = (Delay*)calloc(1, sizeof(Delay));
    if (!self) {
        return NULL;
    }

    double rate = sample_rate;
    if (!isfinite(rate) || rate <= 0.0) {
        rate = 48000.0;
    }
    self->rate = (float)rate;

    /* One second of delay must fit without wrapping over unwritten memory. */
    uint32_t order = DELAY_MIN_ORDER;
    while (order < DELAY_MAX_ORDER && (1u << order) < (uint32_t)rate + 4u) {
        ++order;
    }
    const uint32_t size = 1u << order;
    self->mask = size - 1u;

    self->buffer_l = (float*)calloc(size, sizeof(float));
    self->buffer_r = (float*)calloc(size, sizeof(float));
    if (!self->buffer_l || !self->buffer_r) {
        free(self->buffer_l);
        free(self->buffer_r);
        free(self);
        return NULL;
    }

    /* Filled once; run() only reads the table via phasor recurrence. */
    for (uint32_t i = 0; i < DELAY_LFO_TABLE_SIZE; ++i) {
        self->lfo_table[i] = sinf(DELAY_TWO_PI * (float)i / (float)DELAY_LFO_TABLE_SIZE);
    }

    /* Slow, deliberately unrelated rates give independent L/R wow and flutter. */
    self->phase_step_l = 0.31f / self->rate;
    self->phase_step_r = 0.43f / self->rate;

    return (LV2_Handle)self;
}

static void connect_port(LV2_Handle instance, uint32_t port, void* data) {
    Delay* self = (Delay*)instance;
    switch (port) {
        case 0:  self->in_l      = (const float*)data; break;
        case 1:  self->in_r      = (const float*)data; break;
        case 2:  self->out_l     = (float*)data; break;
        case 3:  self->out_r     = (float*)data; break;
        case 4:  self->time      = (const float*)data; break;
        case 5:  self->feedback  = (const float*)data; break;
        case 6:  self->wet       = (const float*)data; break;
        case 7:  self->time_r    = (const float*)data; break;
        case 8:  self->mode      = (const float*)data; break;
        case 9:  self->tone      = (const float*)data; break;
        case 10: self->mod       = (const float*)data; break;
        case 11: self->drive     = (const float*)data; break;
        default: break;
    }
}

static void activate(LV2_Handle instance) {
    Delay* self = (Delay*)instance;
    const uint32_t size = self->mask + 1u;

    memset(self->buffer_l, 0, size * sizeof(float));
    memset(self->buffer_r, 0, size * sizeof(float));
    self->write_l = 0;
    self->write_r = 0;
    self->lp_l = 0.0f;
    self->lp_r = 0.0f;
    self->phase_l = 0.0f;
    self->phase_r = 0.25f;

    /* Prime the smoothed values from the current ports (or TTL defaults). */
    self->delay_l = clamp_delay(control_value(self->time, 0.5f, 0.0f, 1.0f) *
                                DELAY_MAX_SECONDS * self->rate, size);
    self->delay_r = clamp_delay(control_value(self->time_r, 0.375f, 0.0f, 1.0f) *
                                DELAY_MAX_SECONDS * self->rate, size);
    self->feedback_amount = control_value(self->feedback, 0.3f, 0.0f, 1.0f);
    if (self->feedback_amount > DELAY_MAX_FEEDBACK) {
        self->feedback_amount = DELAY_MAX_FEEDBACK;
    }

    float tone = control_value(self->tone, 6000.0f, 1000.0f, 16000.0f);
    const float nyquist_limit = 0.45f * self->rate;
    if (tone > nyquist_limit) {
        tone = nyquist_limit;
    }
    self->filter_alpha = 1.0f - expf(-DELAY_TWO_PI * tone / self->rate);

    self->mod_depth = control_value(self->mod, 0.15f, 0.0f, 1.0f) * 0.01f * self->rate;
    self->drive_amount = control_value(self->drive, 0.20f, 0.0f, 1.0f);
}

static void run(LV2_Handle instance, uint32_t n_samples) {
    Delay* self = (Delay*)instance;
    if (n_samples == 0 || !self->in_l || !self->in_r || !self->out_l || !self->out_r) {
        return;
    }

    const uint32_t size = self->mask + 1u;
    const float wet_gain = control_value(self->wet, 0.5f, 0.0f, 1.0f);
    const int mode = (int)control_value(self->mode, 1.0f, 0.0f, 2.0f);

    const float target_l = clamp_delay(control_value(self->time, 0.5f, 0.0f, 1.0f) *
                                       DELAY_MAX_SECONDS * self->rate, size);
    const float target_r = clamp_delay(control_value(self->time_r, 0.375f, 0.0f, 1.0f) *
                                       DELAY_MAX_SECONDS * self->rate, size);
    float target_fb = control_value(self->feedback, 0.3f, 0.0f, 1.0f);
    if (target_fb > DELAY_MAX_FEEDBACK) {
        target_fb = DELAY_MAX_FEEDBACK;
    }

    float tone = control_value(self->tone, 6000.0f, 1000.0f, 16000.0f);
    const float nyquist_limit = 0.45f * self->rate;
    if (tone > nyquist_limit) {
        tone = nyquist_limit;
    }
    const float target_alpha = 1.0f - expf(-DELAY_TWO_PI * tone / self->rate);
    const float target_mod = control_value(self->mod, 0.15f, 0.0f, 1.0f) * 0.01f * self->rate;
    const float target_drive = control_value(self->drive, 0.20f, 0.0f, 1.0f);

    /* Linear per-block ramps keep every control free of zipper noise. */
    const float steps = (float)n_samples;
    const float step_l = (target_l - self->delay_l) / steps;
    const float step_r = (target_r - self->delay_r) / steps;
    const float step_fb = (target_fb - self->feedback_amount) / steps;
    const float step_alpha = (target_alpha - self->filter_alpha) / steps;
    const float step_mod = (target_mod - self->mod_depth) / steps;
    const float step_drive = (target_drive - self->drive_amount) / steps;

    for (uint32_t i = 0; i < n_samples; ++i) {
        self->delay_l += step_l;
        self->delay_r += step_r;
        self->feedback_amount += step_fb;
        self->filter_alpha += step_alpha;
        self->mod_depth += step_mod;
        self->drive_amount += step_drive;

        float distance_l = self->delay_l;
        float distance_r = self->delay_r;

        if (mode == 2) {
            self->phase_l += self->phase_step_l;
            if (self->phase_l >= 1.0f) {
                self->phase_l -= 1.0f;
            }
            self->phase_r += self->phase_step_r;
            if (self->phase_r >= 1.0f) {
                self->phase_r -= 1.0f;
            }
            distance_l = clamp_delay(distance_l + lfo_read(self->lfo_table, self->phase_l) *
                                     self->mod_depth, size);
            distance_r = clamp_delay(distance_r + lfo_read(self->lfo_table, self->phase_r) *
                                     self->mod_depth, size);
        }

        const float echo_l = delay_read(self->buffer_l, self->write_l, distance_l, self->mask);
        const float echo_r = delay_read(self->buffer_r, self->write_r, distance_r, self->mask);

        float feedback_l;
        float feedback_r;
        if (mode == 0) {
            /* Clean dual mono delays: each channel feeds back into itself. */
            feedback_l = echo_l;
            feedback_r = echo_r;
        } else if (mode == 1) {
            /* Ping-pong: cross-feed the echoes, keep both stereo inputs. */
            feedback_l = echo_r;
            feedback_r = echo_l;
        } else {
            /* Tape: cross-fed echoes, low-passed and softly saturated. */
            self->lp_l = kill_denormals(self->lp_l + self->filter_alpha * (echo_l - self->lp_l));
            self->lp_r = kill_denormals(self->lp_r + self->filter_alpha * (echo_r - self->lp_r));
            feedback_l = tape_saturate(self->lp_r, self->drive_amount);
            feedback_r = tape_saturate(self->lp_l, self->drive_amount);
        }

        const float input_l = self->in_l[i];
        const float input_r = self->in_r[i];

        self->buffer_l[self->write_l] = kill_denormals(input_l + self->feedback_amount * feedback_l);
        self->buffer_r[self->write_r] = kill_denormals(input_r + self->feedback_amount * feedback_r);
        self->write_l = (self->write_l + 1u) & self->mask;
        self->write_r = (self->write_r + 1u) & self->mask;

        /* Unity dry, user-controlled wet; reads happen before writes, so
         * in-place (input == output) blocks are safe. */
        self->out_l[i] = kill_denormals(input_l + wet_gain * echo_l);
        self->out_r[i] = kill_denormals(input_r + wet_gain * echo_r);
    }

    self->delay_l = target_l;
    self->delay_r = target_r;
    self->feedback_amount = target_fb;
    self->filter_alpha = target_alpha;
    self->mod_depth = target_mod;
    self->drive_amount = target_drive;
}

static void cleanup(LV2_Handle instance) {
    Delay* self = (Delay*)instance;
    if (self) {
        free(self->buffer_l);
        free(self->buffer_r);
        free(self);
    }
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
