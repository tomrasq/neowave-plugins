#include <lv2/core/lv2.h>
#include <math.h>
#include <stdbool.h>
#include <stdlib.h>

/*
 * Grumpy Limiter — stereo-linked true-peak brickwall limiter.
 *
 * Signal path:
 *   1. 4x linear-phase polyphase upsampling (Kaiser-windowed sinc, ~72 dB
 *      image rejection) so inter-sample peaks are visible to the limiter.
 *   2. Input gain = Auto Level (optional slow peak follower) + Drive.
 *   3. 2 ms lookahead peak limiter running at 4x rate. An exact monotonic
 *      deque tracks the maximum stereo peak over the lookahead window, so the
 *      level detector rises *before* a transient arrives. That peak is smoothed
 *      into an envelope (0.15 ms attack, program-dependent release) whose
 *      reciprocal sets the gain: brief spikes recover in ~25 ms while sustained
 *      material uses the Release knob. Smoothing the envelope rather than
 *      pinning each sample to the ceiling preserves the waveform's shape.
 *   4. Linear-phase 4x downsampling with the same prototype filter, plus a
 *      final sample-accurate ceiling clamp as a safety net.
 *
 * Ports:
 *   0 in_l        audio in (left; also feeds right if in_r is unconnected)
 *   1 out_l       audio out (left)
 *   2 ceiling     control in, dBTP (-12..0, default -0.3)
 *   3 drive       control in, dB (-12..18, default 0)
 *   4 release     control in, ms (10..500, default 100)
 *   5 auto_level  control in, 0/1 (default 1)
 *   6 in_r        audio in (right)
 *   7 out_r       audio out (right)
 *   8 latency     control out, lookahead + filter delay in samples
 */

#define OS          4
#define FIR_LEN     325                        /* odd: integer FIR group delay (162 @ 4x) */
#define FIR_CENTER  ((FIR_LEN - 1) / 2)        /* 162 @ 4x */
#define TAPS        ((FIR_LEN + OS - 1) / OS)  /* 82 per polyphase branch */
#define LOOKAHEAD_MS 2.0
#define ATTACK_MS    0.15
#define AUTO_UP_S    2.0
#define AUTO_DOWN_S  0.20
#define AUTO_DECAY_S 3.0
#define AUTO_GATE    0.0018f                   /* ~-55 dBFS */
#define MAX_AUTO_GAIN 8.0f                     /* +18 dB */
/* Internal headroom below the requested ceiling: covers inter-sample
 * reconstruction overshoot introduced when the 4x-limited signal is decimated
 * back to 1x (up to ~0.1 dB on bright material), so EBU R128 true-peak
 * readings stay at or below the ceiling. */
#define CEILING_MARGIN 0.974f                  /* ~-0.23 dB */

typedef enum {
    PORT_IN_L      = 0,
    PORT_OUT_L     = 1,
    PORT_CEILING   = 2,
    PORT_DRIVE     = 3,
    PORT_RELEASE   = 4,
    PORT_AUTO      = 5,
    PORT_IN_R      = 6,
    PORT_OUT_R     = 7,
    PORT_LATENCY   = 8,
    PORT_COUNT
} PortIndex;

static float up_taps[OS][TAPS];
static float down_taps[FIR_LEN];
static int taps_ready = 0;

static double bessel_i0(double x) {
    double sum = 1.0;
    double term = 1.0;
    for (int k = 1; k <= 24; ++k) {
        const double v = x * 0.5 / (double)k;
        term *= v * v;
        sum += term;
        if (term < 1e-16 * sum) break;
    }
    return sum;
}

static inline double kaiser_sinc(double d, double beta, double i0_beta,
                                 double fc) {
    if (fabs(d) >= FIR_CENTER) return 0.0;
    const double t = fabs(d) / FIR_CENTER;
    const double arg = beta * sqrt(fmax(0.0, 1.0 - t * t));
    const double w = bessel_i0(arg) / i0_beta;
    const double x = 2.0 * fc * d;
    const double sinc = (fabs(x) < 1e-12) ? 1.0 : sin(M_PI * x) / (M_PI * x);
    return sinc * w;
}

static void ensure_taps(void) {
    if (taps_ready) return;
    /* Stopband must begin at 0.125 cycles/sample (the input Nyquist / first
     * image edge at 4x) to prevent aliasing that would create inter-sample
     * peaks after decimation. With ~72 dB stopband attenuation and a 325-tap
     * Kaiser filter, the transition is ~0.014 wide, so centering it at 0.118
     * puts the passband edge at ~0.111 (21.3 kHz at 48 kHz). */
    const double beta = 7.0;
    const double i0_beta = bessel_i0(beta);
    const double fc = 0.118;

    double sum = 0.0;
    for (int m = 0; m < FIR_LEN; ++m) {
        down_taps[m] = (float)kaiser_sinc((double)m - FIR_CENTER,
                                          beta, i0_beta, fc);
        sum += down_taps[m];
    }
    for (int m = 0; m < FIR_LEN; ++m) down_taps[m] = (float)(down_taps[m] / sum);

    /* Each upsampling phase is a symmetric fractional-delay sinc evaluated at
     * d = (k - (C-p)/OS)*OS, giving all four phases the exact same group
     * delay C/OS with no phase-to-phase timing error. Normalize each branch
     * to unity DC gain. */
    for (int p = 0; p < OS; ++p) {
        const double kc = (FIR_CENTER - (double)p) / (double)OS;
        double ps = 0.0;
        for (int k = 0; k < TAPS; ++k) {
            up_taps[p][k] = (float)(OS * kaiser_sinc(
                ((double)k - kc) * (double)OS, beta, i0_beta, fc));
            ps += up_taps[p][k];
        }
        for (int k = 0; k < TAPS; ++k) up_taps[p][k] = (float)(up_taps[p][k] / ps);
    }
    taps_ready = 1;
}

typedef struct {
    const float *in_l, *in_r;
    float *out_l, *out_r;
    const float *ceiling, *drive, *release, *auto_level;
    float *latency;

    double rate;
    uint32_t lookahead;        /* oversampled samples */
    uint32_t la_cap;           /* deque capacity */
    float att_coef;
    float fast_rel_coef;
    float slow_rel_coef;
    float auto_up_coef;
    float auto_down_coef;
    float auto_decay_coef;
    float sustain_coef;

    /* Polyphase upsampler history: oldest at index 0, newest at TAPS-1. */
    float x_hist[2][TAPS];

    /* Lookahead ring (size = lookahead). */
    float *ring[2];

    /* Monotonic deque of recent stereo peaks: {value, index}. */
    float *deque_val;
    uint64_t *deque_idx;
    uint32_t dq_head, dq_tail;
    uint64_t sample_pos;       /* global 4x sample counter across run() blocks */

    /* Downsampling FIR history at 4x rate. */
    float *down_hist[2];
    uint32_t down_pos;

    /* Limiter state. */
    float env;                 /* smoothed peak envelope, >= ceiling */
    float sustain;             /* 0 = transient, 1 = sustained reduction */
    float auto_peak;
    float auto_gain;
} GrumpyLimiter;

static void reset_state(LV2_Handle instance) {
    GrumpyLimiter *self = (GrumpyLimiter *)instance;
    if (!self) return;
    for (int ch = 0; ch < 2; ++ch) {
        for (int k = 0; k < TAPS; ++k) self->x_hist[ch][k] = 0.0f;
        if (self->ring[ch]) {
            for (uint32_t k = 0; k < self->lookahead; ++k) self->ring[ch][k] = 0.0f;
        }
        if (self->down_hist[ch]) {
            for (uint32_t k = 0; k < FIR_LEN; ++k) self->down_hist[ch][k] = 0.0f;
        }
    }
    self->dq_head = 0;
    self->dq_tail = 0;
    self->sample_pos = 0;
    self->down_pos = 0;
    self->env = 0.0f;
    self->sustain = 0.0f;
    self->auto_peak = 0.0f;
    self->auto_gain = 1.0f;
    if (self->latency) {
        *self->latency = (float)lrint((2.0 * FIR_CENTER + (double)self->lookahead) / (double)OS);
    }
}

static LV2_Handle instantiate(const LV2_Descriptor *desc, double rate,
                              const char *path,
                              const LV2_Feature *const *features) {
    (void)desc; (void)path; (void)features;
    if (rate < 8000.0) return NULL;

    GrumpyLimiter *self = (GrumpyLimiter *)calloc(1, sizeof(GrumpyLimiter));
    if (!self) return NULL;
    ensure_taps();

    self->rate = rate;
    const double os_rate = rate * OS;
    /* Round the lookahead to whole input samples so that the total delay
     * (2*FIR_CENTER + lookahead) / OS is an exact integer at any sample rate. */
    self->lookahead = (uint32_t)lrint(LOOKAHEAD_MS * 0.001 * rate) * OS;
    if (self->lookahead < OS * 16) self->lookahead = OS * 16;
    self->la_cap = self->lookahead + 2;

    self->ring[0] = (float *)calloc(self->lookahead, sizeof(float));
    self->ring[1] = (float *)calloc(self->lookahead, sizeof(float));
    self->deque_val = (float *)malloc(self->la_cap * sizeof(float));
    self->deque_idx = (uint64_t *)malloc(self->la_cap * sizeof(uint64_t));
    self->down_hist[0] = (float *)calloc(FIR_LEN, sizeof(float));
    self->down_hist[1] = (float *)calloc(FIR_LEN, sizeof(float));
    if (!self->ring[0] || !self->ring[1] || !self->deque_val ||
        !self->deque_idx || !self->down_hist[0] || !self->down_hist[1]) {
        free(self->ring[0]); free(self->ring[1]);
        free(self->deque_val); free(self->deque_idx);
        free(self->down_hist[0]); free(self->down_hist[1]);
        free(self);
        return NULL;
    }

    self->att_coef = expf(-1.0f / (float)(ATTACK_MS * 0.001 * os_rate));
    self->fast_rel_coef = expf(-1.0f / (0.025 * os_rate));
    self->auto_up_coef = expf(-1.0f / (AUTO_UP_S * rate));
    self->auto_down_coef = expf(-1.0f / (AUTO_DOWN_S * rate));
    self->auto_decay_coef = expf(-1.0f / (AUTO_DECAY_S * os_rate));
    self->sustain_coef = expf(-1.0f / (0.060 * os_rate));

    reset_state((LV2_Handle)self);
    return (LV2_Handle)self;
}

static void connect_port(LV2_Handle instance, uint32_t port, void *data) {
    GrumpyLimiter *self = (GrumpyLimiter *)instance;
    switch ((PortIndex)port) {
        case PORT_IN_L:    self->in_l      = (const float *)data; break;
        case PORT_OUT_L:   self->out_l     = (float *)data;       break;
        case PORT_CEILING: self->ceiling   = (const float *)data; break;
        case PORT_DRIVE:   self->drive     = (const float *)data; break;
        case PORT_RELEASE: self->release   = (const float *)data; break;
        case PORT_AUTO:    self->auto_level = (const float *)data; break;
        case PORT_IN_R:    self->in_r      = (const float *)data; break;
        case PORT_OUT_R:   self->out_r     = (float *)data;       break;
        case PORT_LATENCY:
            self->latency = (float *)data;
            if (self->latency) {
                *self->latency = (float)lrint((2.0 * FIR_CENTER + (double)self->lookahead) / (double)OS);
            }
            break;
        default: break;
    }
}

static void run(LV2_Handle instance, uint32_t n_samples) {
    GrumpyLimiter *self = (GrumpyLimiter *)instance;
    if (!self || n_samples == 0) return;
    if (!self->in_l && !self->in_r) return;
    if (self->latency) {
        *self->latency = (float)lrint((2.0 * FIR_CENTER + (double)self->lookahead) / (double)OS);
    }

    float ceiling_db = self->ceiling ? *self->ceiling : -0.3f;
    if (ceiling_db > 0.0f) ceiling_db = 0.0f;
    if (ceiling_db < -12.0f) ceiling_db = -12.0f;
    const float ceiling = powf(10.0f, ceiling_db / 20.0f) * CEILING_MARGIN;

    float drive_db = self->drive ? *self->drive : 0.0f;
    if (drive_db > 18.0f) drive_db = 18.0f;
    if (drive_db < -12.0f) drive_db = -12.0f;
    const float drive_gain = powf(10.0f, drive_db / 20.0f);

    float release_ms = self->release ? *self->release : 100.0f;
    if (release_ms < 10.0f) release_ms = 10.0f;
    if (release_ms > 500.0f) release_ms = 500.0f;
    const float slow_rel_coef =
        expf(-1.0f / ((double)release_ms * 0.001 * self->rate * OS));
    const float fast_rel_coef =
        fminf(self->fast_rel_coef, slow_rel_coef);

    const bool auto_on = self->auto_level && *self->auto_level >= 0.5f;
    const uint32_t lookahead = self->lookahead;
    const uint32_t la_cap = self->la_cap;
    const float att_coef = self->att_coef;
    const float sustain_coef = self->sustain_coef;
    const float auto_up_coef = self->auto_up_coef;
    const float auto_down_coef = self->auto_down_coef;
    const float auto_decay_coef = self->auto_decay_coef;
    float env = self->env;
    float sustain = self->sustain;
    float auto_peak = self->auto_peak;
    float auto_gain = self->auto_gain;
    uint32_t dq_head = self->dq_head;
    uint32_t dq_tail = self->dq_tail;
    uint64_t sample_pos = self->sample_pos;

    const bool has_in_l = self->in_l != NULL;
    const bool has_in_r = self->in_r != NULL;
    const bool has_out_l = self->out_l != NULL;
    const bool has_out_r = self->out_r != NULL;
    const float *in_l = self->in_l;
    const float *in_r = self->in_r;
    float *out_l = self->out_l;
    float *out_r = self->out_r;

    for (uint32_t n = 0; n < n_samples; ++n) {
        const float xl = has_in_l ? in_l[n] : 0.0f;
        const float xr = has_in_r ? in_r[n] : (has_in_l ? xl : 0.0f);

        /* Shift upsampler history and insert the newest input sample. */
        for (int ch = 0; ch < 2; ++ch) {
            float *h = self->x_hist[ch];
            for (int k = TAPS - 1; k > 0; --k) h[k] = h[k - 1];
            h[0] = (ch == 0) ? xl : xr;
        }

        for (int p = 0; p < OS; ++p) {
            float ul = 0.0f, ur = 0.0f;
            const float *tl = up_taps[p];
            for (int k = 0; k < TAPS; ++k) {
                ul += tl[k] * self->x_hist[0][k];
                ur += tl[k] * self->x_hist[1][k];
            }

            /* Auto Level: follow the recent true peak and apply just enough
             * makeup to bring it to the ceiling. Only lowers gain fairly
             * quickly; raises it slowly, and freezes in near-silence so pauses
             * do not pump the noise floor up. */
            if (auto_on) {
                const float pre_peak = fmaxf(fabsf(ul), fabsf(ur));
                if (pre_peak > AUTO_GATE) {
                    if (pre_peak > auto_peak) auto_peak = pre_peak;
                    else auto_peak *= auto_decay_coef;
                    float target = ceiling / fmaxf(auto_peak, 1e-6f);
                    if (target > MAX_AUTO_GAIN) target = MAX_AUTO_GAIN;
                    if (target < 1.0f) target = 1.0f;
                    const float coef = (target < auto_gain) ? auto_down_coef
                                                            : auto_up_coef;
                    auto_gain += coef * (target - auto_gain);
                }
            } else {
                auto_gain = 1.0f;
            }

            const float input_gain = drive_gain * auto_gain;
            ul *= input_gain;
            ur *= input_gain;

            const uint64_t m = sample_pos++;
            const float peak = fmaxf(fabsf(ul), fabsf(ur));

            /* Monotonic deque: O(1) amortized sliding maximum over [m-LA, m]. */
            uint32_t tail = dq_tail;
            while (tail != dq_head) {
                const uint32_t prev = (tail == 0) ? la_cap - 1 : tail - 1;
                if (self->deque_val[prev] > peak) break;
                tail = prev;
            }
            self->deque_val[tail] = peak;
            self->deque_idx[tail] = m;
            dq_tail = (tail + 1) % la_cap;
            const uint64_t min_index = (m > lookahead) ? (m - lookahead) : 0;
            while (dq_head != dq_tail && self->deque_idx[dq_head] < min_index) {
                dq_head = (dq_head + 1) % la_cap;
            }
            const float window_peak = self->deque_val[dq_head];

            /* Smooth the lookahead peak into a level envelope so the wave is
             * scaled smoothly instead of flattening its crest. The hard cap
             * below enforces the ceiling if the envelope lags a fast peak. */
            if (window_peak > env) {
                env = window_peak + att_coef * (env - window_peak);
            } else {
                const float rel = fast_rel_coef +
                                  (slow_rel_coef - fast_rel_coef) * sustain;
                env = window_peak + rel * (env - window_peak);
            }
            if (env < ceiling) env = ceiling;
            /* Smooth envelope gain, capped by the instantaneous lookahead
             * requirement so fast transients can never overshoot during the
             * envelope's attack. */
            float gain = ceiling / env;
            const float hard_gain = ceiling / fmaxf(window_peak, ceiling);
            if (gain > hard_gain) gain = hard_gain;
            /* Short reductions recover quickly; sustained limiting eases into
             * the user's Release time to avoid pumping and harmonic distortion. */
            if (gain < 0.999f) {
                sustain += (1.0f - sustain_coef) * (1.0f - sustain);
            } else {
                sustain *= sustain_coef;
            }

            /* Read the sample LA oversampled frames old, then store the current
             * gained sample in its slot. */
            const uint32_t slot = (uint32_t)(m % lookahead);
            const float dl = self->ring[0][slot];
            const float dr = self->ring[1][slot];
            self->ring[0][slot] = ul;
            self->ring[1][slot] = ur;

            const float vl = dl * gain;
            const float vr = dr * gain;

            /* Push limited 4x samples into the decimation FIR ring. */
            self->down_hist[0][self->down_pos] = vl;
            self->down_hist[1][self->down_pos] = vr;
            self->down_pos = (self->down_pos + 1) % FIR_LEN;

            if (p == 0) {
                /* Decimate at the newest sample: sum_{j=0..FIR_LEN-1}
                 * v[4n-j] * down_taps[j]. down_pos points at the next write
                 * slot (the oldest sample), so the newest is one slot back. */
                float yl = 0.0f, yr = 0.0f;
                uint32_t idx = (self->down_pos == 0)
                                   ? FIR_LEN - 1 : self->down_pos - 1;
                for (int j = 0; j < FIR_LEN; ++j) {
                    yl += down_taps[j] * self->down_hist[0][idx];
                    yr += down_taps[j] * self->down_hist[1][idx];
                    idx = (idx == 0) ? FIR_LEN - 1 : idx - 1;
                }
                if (yl > ceiling) yl = ceiling;
                else if (yl < -ceiling) yl = -ceiling;
                if (yr > ceiling) yr = ceiling;
                else if (yr < -ceiling) yr = -ceiling;
                if (has_out_l) out_l[n] = yl;
                if (has_out_r) out_r[n] = yr;
            }
        }
    }

    self->env = env;
    self->sustain = sustain;
    self->auto_peak = auto_peak;
    self->auto_gain = auto_gain;
    self->dq_head = dq_head;
    self->dq_tail = dq_tail;
    self->sample_pos = sample_pos;
}

static void cleanup(LV2_Handle instance) {
    GrumpyLimiter *self = (GrumpyLimiter *)instance;
    if (!self) return;
    free(self->ring[0]);
    free(self->ring[1]);
    free(self->deque_val);
    free(self->deque_idx);
    free(self->down_hist[0]);
    free(self->down_hist[1]);
    free(self);
}

static const LV2_Descriptor descriptor = {
    .URI = "https://grumpydog.dev/plugins/limiter",
    .instantiate = instantiate,
    .connect_port = connect_port,
    .activate = reset_state,
    .run = run,
    .deactivate = NULL,
    .cleanup = cleanup,
    .extension_data = NULL
};

LV2_SYMBOL_EXPORT const LV2_Descriptor *lv2_descriptor(uint32_t index) {
    return (index == 0) ? &descriptor : NULL;
}
