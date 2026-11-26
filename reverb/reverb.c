/*
 * Grumpy Plate Reverb - true-stereo algorithmic plate reverb.
 *
 * Algorithm: Jon Dattorro, "Effect Design Part 1: Reverberator and Other
 * Filters", Journal of the Audio Engineering Society 45(9), 1997.
 * The figure-eight topology, the delay lengths (at the paper's 29.761 kHz
 * reference rate) and the multi-tap stereo output structure are from that
 * paper.  The following public-domain / permissively licensed references
 * were consulted for the topology and the tap table (no proprietary code
 * was copied):
 *
 *   https://github.com/el-visio/dattorro-verb            (MIT)
 *   https://github.com/anantrohmetra/Dattorro-reverb-pd   (CC0)
 *   https://faustlibraries.grame.fr/libs/reverbs/         (Faust reverbs.lib)
 *   https://ccrma.stanford.edu/~dattorro/EffectDesignPart1.pdf
 *
 * Unlike the mono-summed algorithm in the paper, this plugin runs two
 * decorrelated tanks: tank 0 is fed mainly from the left input and tank 1
 * mainly from the right input.  Each tank produces its own Dattorro stereo
 * tap pair; the pairs are cross-blended so a left-only excitation stays
 * left-dominant while the tail remains wide and evolving.
 */

#include <lv2/core/lv2.h>
#include <math.h>
#include <stdint.h>
#include <stdlib.h>
#include <string.h>

#define REF_SAMPLE_RATE  29761.0f   /* sample rate of Dattorro's length table */
#define DENORM_LIMIT     1e-20f
#define MAX_RING_CAP     (1u << 18) /* power-of-two upper bound per delay line */
#define MAX_SIZE_SCALE   1.40f      /* allocation headroom for room_size */
#define MAX_TANK_SPREAD  1.03f      /* allocation headroom for tank detuning */

#define NUM_IN_DIFFUSERS 4
#define NUM_HALVES       2
#define NUM_TANKS        2

/* Dattorro Table 1: input diffusers and tank half delay lengths. */
static const float IN_DIFF_BASE[NUM_IN_DIFFUSERS] = { 142.0f, 107.0f, 379.0f, 277.0f };
static const float D1_BASE[NUM_HALVES]             = { 672.0f, 908.0f };
static const float PRE_BASE[NUM_HALVES]            = { 4453.0f, 4217.0f };
static const float D2_BASE[NUM_HALVES]             = { 1800.0f, 2656.0f };
static const float POST_BASE[NUM_HALVES]           = { 3720.0f, 3163.0f };

/* Dattorro Table 2 output taps, in half order: pre(near, far, third),
 * decay-diffuser-2(near, far), post(near, far). */
static const float TAP_BASE[NUM_HALVES][7] = {
    { 353.0f, 3627.0f, 1990.0f, 187.0f, 1228.0f, 1066.0f, 2673.0f },
    { 353.0f, 3627.0f, 2111.0f, 335.0f, 1913.0f,  121.0f, 1996.0f }
};

/* Slow, decorrelated triangular excursions on the two modulated allpasses. */
static const float LFO_RATE[NUM_TANKS][NUM_HALVES] = {
    { 0.19f, 0.23f },
    { 0.17f, 0.29f }
};
static const float TANK_SPREAD[NUM_TANKS] = { 1.0f, 1.021f };

enum {
    T_PRE_NEAR = 0, T_PRE_FAR, T_PRE_THIRD,
    T_D2_NEAR, T_D2_FAR, T_POST_NEAR, T_POST_FAR,
    NUM_TAPS
};

/* Power-of-two circular buffer: one conditional update per write. */
typedef struct {
    float*   data;
    uint32_t mask;
    uint32_t w;
} Ring;

typedef struct {
    Ring ring;
} Allpass;

typedef struct {
    float z;
} OnePole;

typedef struct {
    Allpass  in_diff[NUM_IN_DIFFUSERS];
    Allpass  d1[NUM_HALVES];       /* modulated decay-diffusion allpass */
    Ring     pre[NUM_HALVES];      /* pre-damping delay */
    OnePole  damp[NUM_HALVES];
    Allpass  d2[NUM_HALVES];       /* decay-diffusion allpass 2 */
    Ring     post[NUM_HALVES];     /* post-damping delay */
    float    lfo_phase[NUM_HALVES];
} Tank;

typedef struct {
    float decay;
    float high_damp;
    float room;
    float predelay;
    float wet;
    float dry;
    float diffusion;
    float low_cut;
    float high_cut;
} Params;

typedef struct {
    /* Audio ports 0..3 */
    float* input_l;
    float* input_r;
    float* output_l;
    float* output_r;

    /* Control ports 4..12 */
    float* decay;
    float* high_damp;
    float* room_size;
    float* predelay;
    float* wet;
    float* dry;
    float* diffusion;
    float* low_cut;
    float* high_cut;

    /* DSP state */
    Tank    tank[NUM_TANKS];
    Ring    pre_delay_lines[NUM_HALVES];
    OnePole in_lp[NUM_HALVES];
    OnePole in_hp[NUM_HALVES];
    OnePole out_lp[NUM_HALVES];

    Params  param;                 /* smoothed control values */
    int     snap_params;
    double  sample_rate;
} ReverbLV2;

static inline float clampf(float x, float lo, float hi) {
    return (x < lo) ? lo : ((x > hi) ? hi : x);
}

/* ------------------------------ ring buffers ------------------------------ */

static void ring_alloc_samples(Ring* r, uint32_t needed) {
    uint32_t cap = 16;
    while (cap < needed && cap < MAX_RING_CAP) {
        cap <<= 1;
    }
    if (cap > MAX_RING_CAP) {
        cap = MAX_RING_CAP;
    }
    r->data = (float*)calloc(cap, sizeof(float));
    r->mask = cap - 1;
    r->w = 0;
}

static void ring_alloc_scaled(Ring* r, float base, float sr_scale, float extra) {
    float needf = base * sr_scale * MAX_SIZE_SCALE * MAX_TANK_SPREAD + extra + 8.0f;
    uint32_t needed = (uint32_t)ceilf(needf);
    ring_alloc_samples(r, needed);
}

static void ring_free(Ring* r) {
    free(r->data);
    r->data = NULL;
    r->mask = 0;
    r->w = 0;
}

static void ring_clear(Ring* r) {
    if (r->data) {
        memset(r->data, 0, ((size_t)r->mask + 1u) * sizeof(float));
    }
    r->w = 0;
}

static inline void ring_write(Ring* r, float v) {
    uint32_t idx = r->w & r->mask;
    r->data[idx] = v;
    idx++;
    r->w = (idx > r->mask) ? 0u : idx;
}

static inline float ring_read(const Ring* r, uint32_t delay) {
    return r->data[(r->w - delay) & r->mask];
}

/* Fractional read for smooth pre-delay and excursion modulation. */
static inline float ring_read_frac(const Ring* r, float delay) {
    int32_t whole = (int32_t)delay;
    float frac = delay - (float)whole;
    float a = ring_read(r, (uint32_t)whole);
    float b = ring_read(r, (uint32_t)(whole + 1));
    return a + frac * (b - a);
}

static inline float ring_write_read(Ring* r, float v, uint32_t delay) {
    ring_write(r, v);
    return ring_read(r, delay);
}

static inline uint32_t samples_for(float base, float sr_scale, const Ring* r) {
    uint32_t d = (uint32_t)(base * sr_scale + 0.5f);
    uint32_t max_d = r->mask ? r->mask : 1u;
    return (d < 1u) ? 1u : ((d > max_d) ? max_d : d);
}

/* ------------------------------ DSP primitives ---------------------------- */

/* Schroeder allpass: y = d - a*x, state = x + a*y.  |a| < 1 is lossless. */
static inline float ap_run(Allpass* ap, float in, float delayed, float coeff) {
    float y = delayed - coeff * in;
    if (fabsf(y) < DENORM_LIMIT) {
        y = 0.0f;
    }
    float state = in + coeff * y;
    if (fabsf(state) < DENORM_LIMIT) {
        state = 0.0f;
    }
    ring_write(&ap->ring, state);
    return y;
}

static inline float lp_run(OnePole* f, float in, float coeff) {
    float z = f->z + coeff * (in - f->z);
    if (fabsf(z) < DENORM_LIMIT) {
        z = 0.0f;
    }
    f->z = z;
    return z;
}

static inline float hp_run(OnePole* f, float in, float coeff) {
    float z = f->z + coeff * (in - f->z);
    if (fabsf(z) < DENORM_LIMIT) {
        z = 0.0f;
    }
    f->z = z;
    return in - z;
}

static void tank_clear(Tank* t) {
    for (int i = 0; i < NUM_IN_DIFFUSERS; ++i) {
        ring_clear(&t->in_diff[i].ring);
    }
    for (int h = 0; h < NUM_HALVES; ++h) {
        ring_clear(&t->d1[h].ring);
        ring_clear(&t->pre[h]);
        ring_clear(&t->d2[h].ring);
        ring_clear(&t->post[h]);
        t->damp[h].z = 0.0f;
    }
}

/* ------------------------------- LV2 glue -------------------------------- */

static void cleanup(LV2_Handle instance);

static LV2_Handle instantiate(const LV2_Descriptor* desc,
                              double rate,
                              const char* path,
                              const LV2_Feature* const* features) {
    (void)desc;
    (void)path;
    (void)features;

    ReverbLV2* self = (ReverbLV2*)calloc(1, sizeof(ReverbLV2));
    if (!self) {
        return NULL;
    }
    self->sample_rate = (rate > 1000.0) ? rate : 44100.0;
    float sr_scale = (float)self->sample_rate / REF_SAMPLE_RATE;

    for (int t = 0; t < NUM_TANKS; ++t) {
        Tank* tank = &self->tank[t];
        float spread = TANK_SPREAD[t];
        for (int i = 0; i < NUM_IN_DIFFUSERS; ++i) {
            ring_alloc_scaled(&tank->in_diff[i].ring, IN_DIFF_BASE[i], sr_scale, 4.0f);
        }
        for (int h = 0; h < NUM_HALVES; ++h) {
            ring_alloc_scaled(&tank->d1[h].ring, D1_BASE[h] * spread, sr_scale, 512.0f);
            ring_alloc_scaled(&tank->pre[h], PRE_BASE[h] * spread, sr_scale, 8.0f);
            ring_alloc_scaled(&tank->d2[h].ring, D2_BASE[h] * spread, sr_scale, 8.0f);
            ring_alloc_scaled(&tank->post[h], POST_BASE[h] * spread, sr_scale, 8.0f);
        }
    }

    /* 200 ms of pre-delay at the actual sample rate, plus headroom. */
    uint32_t pd_needed = (uint32_t)(0.2f * (float)self->sample_rate) + 32u;
    for (int h = 0; h < NUM_HALVES; ++h) {
        ring_alloc_samples(&self->pre_delay_lines[h], pd_needed);
    }

    for (int t = 0; t < NUM_TANKS; ++t) {
        Tank* tank = &self->tank[t];
        for (int i = 0; i < NUM_IN_DIFFUSERS; ++i) {
            if (!tank->in_diff[i].ring.data) goto fail;
        }
        for (int h = 0; h < NUM_HALVES; ++h) {
            if (!tank->d1[h].ring.data || !tank->d2[h].ring.data ||
                !tank->pre[h].data || !tank->post[h].data) {
                goto fail;
            }
        }
    }
    for (int h = 0; h < NUM_HALVES; ++h) {
        if (!self->pre_delay_lines[h].data) goto fail;
    }

    self->snap_params = 1;
    return (LV2_Handle)self;

fail:
    cleanup((LV2_Handle)self);
    return NULL;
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
        default: break;
    }
}

static void activate(LV2_Handle instance) {
    ReverbLV2* self = (ReverbLV2*)instance;

    for (int t = 0; t < NUM_TANKS; ++t) {
        tank_clear(&self->tank[t]);
    }
    for (int h = 0; h < NUM_HALVES; ++h) {
        ring_clear(&self->pre_delay_lines[h]);
        self->in_lp[h].z = 0.0f;
        self->in_hp[h].z = 0.0f;
        self->out_lp[h].z = 0.0f;
    }
    self->tank[0].lfo_phase[0] = 0.13f;
    self->tank[0].lfo_phase[1] = 0.61f;
    self->tank[1].lfo_phase[0] = 0.37f;
    self->tank[1].lfo_phase[1] = 0.83f;
    self->snap_params = 1;
}

static void run(LV2_Handle instance, uint32_t n_samples) {
    ReverbLV2* self = (ReverbLV2*)instance;
    const float sr = (float)self->sample_rate;
    const float two_pi = 6.28318530718f;

    if (!self->input_l || !self->input_r || !self->output_l || !self->output_r ||
        !self->decay || !self->high_damp || !self->room_size || !self->predelay ||
        !self->wet || !self->dry || !self->diffusion || !self->low_cut || !self->high_cut) {
        return;
    }

    /* Control mapping: decay -> tank feedback (T60), high_damp -> tank HF
     * damping, room_size -> delay-size/diffusion spread, predelay -> pre-delay,
     * wet/dry -> final mix, diffusion -> allpass coefficients, low_cut ->
     * input highpass, high_cut -> input/output bandwidth lowpass. */
    /* ---- read and smooth controls (one coefficient per block) ---- */
    Params target;
    target.decay = clampf(*self->decay, 0.1f, 10.0f);
    target.high_damp = clampf(*self->high_damp, 1000.0f, 20000.0f);
    target.room = clampf(*self->room_size, 0.1f, 2.0f);
    target.predelay = clampf(*self->predelay, 0.0f, 200.0f);
    target.wet = clampf(*self->wet, 0.0f, 1.0f);
    target.dry = clampf(*self->dry, 0.0f, 1.0f);
    target.diffusion = clampf(*self->diffusion, 0.0f, 1.0f);
    target.low_cut = clampf(*self->low_cut, 20.0f, 20000.0f);
    target.high_cut = clampf(*self->high_cut, 20.0f, 20000.0f);

    if (self->snap_params) {
        self->param = target;
        self->snap_params = 0;
    } else {
        float smooth_a = 1.0f - expf(-(float)n_samples / (0.025f * sr));
        smooth_a = clampf(smooth_a, 0.0f, 1.0f);
        self->param.decay     += smooth_a * (target.decay - self->param.decay);
        self->param.high_damp += smooth_a * (target.high_damp - self->param.high_damp);
        self->param.room      += smooth_a * (target.room - self->param.room);
        self->param.predelay  += smooth_a * (target.predelay - self->param.predelay);
        self->param.wet       += smooth_a * (target.wet - self->param.wet);
        self->param.dry       += smooth_a * (target.dry - self->param.dry);
        self->param.diffusion += smooth_a * (target.diffusion - self->param.diffusion);
        self->param.low_cut   += smooth_a * (target.low_cut - self->param.low_cut);
        self->param.high_cut  += smooth_a * (target.high_cut - self->param.high_cut);
    }

    /* ---- derive all delays and coefficients once per block ---- */
    float room_scale = exp2f(0.46f * (self->param.room - 1.0f));
    room_scale = clampf(room_scale, 0.75f, MAX_SIZE_SCALE);
    float sr_scale = sr / REF_SAMPLE_RATE;
    float time_scale = sr_scale * room_scale;

    uint32_t in_delay[NUM_IN_DIFFUSERS];
    for (int j = 0; j < NUM_IN_DIFFUSERS; ++j) {
        in_delay[j] = samples_for(IN_DIFF_BASE[j], time_scale,
                                  &self->tank[0].in_diff[j].ring);
    }

    /* Map diffusion: 0.5 -> Dattorro's 0.75 / 0.625 / -0.7 / 0.5. */
    float diff_extra = 0.03f * (self->param.room - 1.0f);
    float diff12 = clampf(0.55f + 0.40f * self->param.diffusion + diff_extra, 0.30f, 0.94f);
    float diff34 = clampf(0.45f + 0.35f * self->param.diffusion + diff_extra, 0.25f, 0.90f);
    float dec_diff1 = -(0.60f + 0.20f * self->param.diffusion);
    float dec_diff2 = 0.35f + 0.30f * self->param.diffusion;
    float in_coeff[NUM_IN_DIFFUSERS] = { diff12, diff12, diff34, diff34 };

    float freq_scale = sr_scale * room_scale;
    float lfo_depth_base = 4.0f * freq_scale;

    uint32_t pre_len[NUM_TANKS][NUM_HALVES];
    uint32_t d2_len[NUM_TANKS][NUM_HALVES];
    uint32_t post_len[NUM_TANKS][NUM_HALVES];
    float d1_len[NUM_TANKS][NUM_HALVES];
    uint32_t tap_samples[NUM_TANKS][NUM_HALVES][NUM_TAPS];
    float lfo_depth[NUM_TANKS][NUM_HALVES];
    float lfo_inc[NUM_TANKS][NUM_HALVES];
    float half_time[NUM_TANKS] = { 0.0f, 0.0f };

    for (int t = 0; t < NUM_TANKS; ++t) {
        Tank* tank = &self->tank[t];
        float spread = TANK_SPREAD[t];
        for (int h = 0; h < NUM_HALVES; ++h) {
            float tank_time_scale = time_scale * spread;
            d1_len[t][h] = D1_BASE[h] * tank_time_scale;
            pre_len[t][h] = samples_for(PRE_BASE[h], tank_time_scale, &tank->pre[h]);
            d2_len[t][h] = samples_for(D2_BASE[h], tank_time_scale, &tank->d2[h].ring);
            post_len[t][h] = samples_for(POST_BASE[h], tank_time_scale, &tank->post[h]);
            for (int k = 0; k < NUM_TAPS; ++k) {
                uint32_t td = (uint32_t)(TAP_BASE[h][k] * tank_time_scale + 0.5f);
                uint32_t mask = (k < T_D2_NEAR) ? tank->pre[h].mask :
                                ((k < T_POST_NEAR) ? tank->d2[h].ring.mask :
                                                     tank->post[h].mask);
                td = (td < 1u) ? 1u : ((td > mask) ? mask : td);
                tap_samples[t][h][k] = td;
            }
            lfo_depth[t][h] = fminf(lfo_depth_base * spread, 0.12f * d1_len[t][h]);
            lfo_depth[t][h] = fmaxf(lfo_depth[t][h], 0.5f);
            lfo_inc[t][h] = LFO_RATE[t][h] / sr;
            half_time[t] += (d1_len[t][h] + (float)pre_len[t][h] +
                             (float)d2_len[t][h] + (float)post_len[t][h]) / sr;
        }
    }

    /* Two decay gains per half-loop, four per complete cross-coupled cycle.
     * This gives an amplitude T60 of `decay` seconds, independent of size. */
    float loop_time = 0.5f * (half_time[0] + half_time[1]);
    float feedback = expf(-6.9077553f * loop_time / (4.0f * self->param.decay));
    feedback = clampf(feedback, 0.02f, 0.985f);

    /* One-pole coefficients.  Higher high_damp => larger coefficient => less
     * high-frequency loss in the tank. */
    float damp_freq = fminf(self->param.high_damp, 0.49f * sr);
    float damp_coeff = 1.0f - expf(-two_pi * damp_freq / sr);
    damp_coeff = clampf(damp_coeff, 0.002f, 0.9995f);

    float hc_freq = fminf(self->param.high_cut, 0.49f * sr);
    float hc_coeff = clampf(1.0f - expf(-two_pi * hc_freq / sr), 0.0f, 1.0f);
    float lc_freq = fminf(self->param.low_cut, 0.49f * sr);
    float lc_coeff = clampf(1.0f - expf(-two_pi * lc_freq / sr), 0.0f, 1.0f);

    /* Slow fills of long tails rise with decay time; compensate gently. */
    float tail_gain = powf(2.5f / self->param.decay, 0.25f);
    tail_gain = clampf(tail_gain, 0.55f, 1.35f);
    float wet_scale = 0.34f * tail_gain;

    float predelay_samples = 1.0f + 0.001f * self->param.predelay * sr;
    float max_pd = (float)(self->pre_delay_lines[0].mask ? self->pre_delay_lines[0].mask : 1u) - 2.0f;
    if (predelay_samples > max_pd) {
        predelay_samples = max_pd;
    }

    /* ---- per-sample processing ---- */
    for (uint32_t i = 0; i < n_samples; ++i) {
        float in_l = self->input_l[i];
        float in_r = self->input_r[i];

        /* Input bandwidth stage: high-cut lowpass then low-cut highpass. */
        float filt_l = lp_run(&self->in_lp[0], in_l, hc_coeff);
        filt_l = hp_run(&self->in_hp[0], filt_l, lc_coeff);
        float filt_r = lp_run(&self->in_lp[1], in_r, hc_coeff);
        filt_r = hp_run(&self->in_hp[1], filt_r, lc_coeff);

        float pd_l = ring_read_frac(&self->pre_delay_lines[0], predelay_samples);
        float pd_r = ring_read_frac(&self->pre_delay_lines[1], predelay_samples);
        ring_write(&self->pre_delay_lines[0], filt_l);
        ring_write(&self->pre_delay_lines[1], filt_r);

        /* Mostly separate feeds; the small cross-feed keeps the two tanks
         * cooperating on centered material without collapsing the image. */
        float feed[NUM_TANKS] = {
            0.95f * pd_l + 0.05f * pd_r,
            0.95f * pd_r + 0.05f * pd_l
        };
        float tank_out[NUM_TANKS][NUM_HALVES];

        for (int t = 0; t < NUM_TANKS; ++t) {
            Tank* tank = &self->tank[t];
            float d1d[NUM_HALVES];

            for (int h = 0; h < NUM_HALVES; ++h) {
                float phase = tank->lfo_phase[h] + lfo_inc[t][h];
                if (phase >= 1.0f) {
                    phase -= 1.0f;
                }
                tank->lfo_phase[h] = phase;
                float tri = 2.0f * (1.0f - 2.0f * fabsf(phase - 0.5f)) - 1.0f;
                d1d[h] = d1_len[t][h] + tri * lfo_depth[t][h];
                if (d1d[h] < 1.0f) {
                    d1d[h] = 1.0f;
                }
                float d1_max = (float)(tank->d1[h].ring.mask ?
                                       tank->d1[h].ring.mask - 1u : 1u);
                if (d1d[h] > d1_max) {
                    d1d[h] = d1_max;
                }
            }

            /* Dattorro's four input diffusion allpasses. */
            float x = 0.5f * feed[t];
            for (int j = 0; j < NUM_IN_DIFFUSERS; ++j) {
                float delayed = ring_read(&tank->in_diff[j].ring, in_delay[j]);
                x = ap_run(&tank->in_diff[j], x, delayed, in_coeff[j]);
            }

            /* Snapshot the cross-feedback samples before updating either half. */
            float cross[NUM_HALVES];
            for (int h = 0; h < NUM_HALVES; ++h) {
                cross[h] = ring_read(&tank->post[h], post_len[t][h]);
            }

            /* Figure-eight tank: two coupled halves per Dattorro Fig. 1. */
            for (int h = 0; h < NUM_HALVES; ++h) {
                float y = x + cross[1 - h] * feedback;
                float delayed = ring_read_frac(&tank->d1[h].ring, d1d[h]);
                y = ap_run(&tank->d1[h], y, delayed, dec_diff1);
                y = ring_write_read(&tank->pre[h], y, pre_len[t][h]);
                y = lp_run(&tank->damp[h], y, damp_coeff);
                y *= feedback;
                delayed = ring_read(&tank->d2[h].ring, d2_len[t][h]);
                y = ap_run(&tank->d2[h], y, delayed, dec_diff2);
                ring_write(&tank->post[h], y);
            }

            /* Dattorro Table 2 taps: this tank's own stereo pair.  The
             * opposite half contributes with subtractive taps, exactly as
             * in the paper's YL / YR output combiner. */
            const uint32_t* t0 = tap_samples[t][0];
            const uint32_t* t1 = tap_samples[t][1];
            tank_out[t][0] = ring_read(&tank->pre[1], t1[T_PRE_NEAR])
                           + ring_read(&tank->pre[1], t1[T_PRE_FAR])
                           - ring_read(&tank->d2[1].ring, t1[T_D2_FAR])
                           + ring_read(&tank->post[1], t1[T_POST_FAR])
                           - ring_read(&tank->pre[0], t0[T_PRE_THIRD])
                           - ring_read(&tank->d2[0].ring, t0[T_D2_NEAR])
                           + ring_read(&tank->post[0], t0[T_POST_NEAR]);

            tank_out[t][1] = ring_read(&tank->pre[0], t0[T_PRE_NEAR])
                           + ring_read(&tank->pre[0], t0[T_PRE_FAR])
                           - ring_read(&tank->d2[0].ring, t0[T_D2_FAR])
                           + ring_read(&tank->post[0], t0[T_POST_FAR])
                           - ring_read(&tank->pre[1], t1[T_PRE_THIRD])
                           - ring_read(&tank->d2[1].ring, t1[T_D2_NEAR])
                           - ring_read(&tank->post[1], t1[T_POST_NEAR]);
        }

        /* Cross-blend the two tank pairs: own tank dominates, the other tank
         * adds decorrelated diffusion without summing the inputs to mono. */
        float wet_l = 0.85f * tank_out[0][0] + 0.32f * tank_out[1][0];
        float wet_r = 0.85f * tank_out[1][1] + 0.32f * tank_out[0][1];
        wet_l = lp_run(&self->out_lp[0], wet_l, hc_coeff) * wet_scale;
        wet_r = lp_run(&self->out_lp[1], wet_r, hc_coeff) * wet_scale;

        self->output_l[i] = in_l * self->param.dry + wet_l * self->param.wet;
        self->output_r[i] = in_r * self->param.dry + wet_r * self->param.wet;
    }
}

static void cleanup(LV2_Handle instance) {
    if (!instance) {
        return;
    }
    ReverbLV2* self = (ReverbLV2*)instance;
    for (int t = 0; t < NUM_TANKS; ++t) {
        Tank* tank = &self->tank[t];
        for (int i = 0; i < NUM_IN_DIFFUSERS; ++i) {
            ring_free(&tank->in_diff[i].ring);
        }
        for (int h = 0; h < NUM_HALVES; ++h) {
            ring_free(&tank->d1[h].ring);
            ring_free(&tank->pre[h]);
            ring_free(&tank->d2[h].ring);
            ring_free(&tank->post[h]);
        }
    }
    for (int h = 0; h < NUM_HALVES; ++h) {
        ring_free(&self->pre_delay_lines[h]);
    }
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
