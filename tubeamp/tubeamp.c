#include <lv2/core/lv2.h>
#include <math.h>
#include <stdlib.h>

/* A deliberately small "hot tube" studio saturator. Drive is a smooth tanh
 * shaper; Warmth adds the gentle level-dependent compression, even harmonics,
 * and HF softening associated with studio tube gear. There is no impulse
 * response, oversampling, or per-sample division. */
#define TABLE_LIMIT 4.0f
#define TABLE_SIZE 2049
#define TABLE_SCALE ((TABLE_SIZE - 1) / (2.0f * TABLE_LIMIT))

static float shape_table[TABLE_SIZE];
static int shape_table_ready = 0;

static void ensure_shape_table(void) {
    if (shape_table_ready) return;
    for (int i = 0; i < TABLE_SIZE; ++i) {
        const float x = -TABLE_LIMIT +
                        (2.0f * TABLE_LIMIT) * (float)i / (float)(TABLE_SIZE - 1);
        shape_table[i] = tanhf(x);
    }
    shape_table_ready = 1;
}

static inline float shape_sample(float x) {
    const float pos = (x + TABLE_LIMIT) * TABLE_SCALE;
    if (pos <= 0.0f) return -1.0f;
    if (pos >= (float)(TABLE_SIZE - 1)) return 1.0f;
    const int index = (int)pos;
    const float frac = pos - (float)index;
    return shape_table[index] +
           frac * (shape_table[index + 1] - shape_table[index]);
}

static inline float clamp01(float x) {
    return x < 0.0f ? 0.0f : (x > 1.0f ? 1.0f : x);
}

typedef struct {
    float *input;
    float *output;
    float *drive;
    float *volume;
    float *warmth;

    float rate;
    float dc_r;
    float dc_x;
    float dc_y;
    float lp_y;

    /* Tube-style soft compression envelope. */
    float env;
    float attack_coef;
    float release_coef;
} GrumpyTubeamp;

static LV2_Handle instantiate(const LV2_Descriptor *desc, double rate,
                              const char *path,
                              const LV2_Feature *const *features) {
    (void)desc;
    (void)path;
    (void)features;
    GrumpyTubeamp *self = (GrumpyTubeamp *)calloc(1, sizeof(GrumpyTubeamp));
    if (!self) return NULL;
    if (rate <= 0.0) rate = 48000.0;
    self->rate = (float)rate;

    /* ~20 Hz DC blocker, 3 ms attack and 120 ms release. */
    self->dc_r = expf(-2.0f * 3.14159265f * 20.0f / (float)rate);
    self->attack_coef = 1.0f - expf(-1.0f / (0.003f * (float)rate));
    self->release_coef = 1.0f - expf(-1.0f / (0.120f * (float)rate));
    ensure_shape_table();
    return (LV2_Handle)self;
}

static void connect_port(LV2_Handle instance, uint32_t port, void *data) {
    GrumpyTubeamp *self = (GrumpyTubeamp *)instance;
    switch (port) {
        case 0: self->input = (float *)data; break;
        case 1: self->output = (float *)data; break;
        case 2: self->drive = (float *)data; break;
        case 3: self->volume = (float *)data; break;
        case 4: self->warmth = (float *)data; break;
        default: break;
    }
}

static void run(LV2_Handle instance, uint32_t n_samples) {
    GrumpyTubeamp *self = (GrumpyTubeamp *)instance;
    if (!self || !self->input || !self->output || n_samples == 0) return;

    const float drive = self->drive ? clamp01(*self->drive) : 0.0f;
    const float warmth = self->warmth ? clamp01(*self->warmth) : 0.0f;
    /* Fixed makeup gain keeps the stage hot. Warmth's compression is level
     * seeking, so it does not need a separate volume boost. */
    const float output_gain =
        (self->volume ? clamp01(*self->volume) : 0.5f) * 3.0f;

    /* Drive 0 is a true bypass, and clears the shaping state so re-enabling
     * the effect cannot leak old DC or envelope history into the signal. */
    if (drive <= 0.0f) {
        self->dc_x = 0.0f;
        self->dc_y = 0.0f;
        self->lp_y = 0.0f;
        self->env = 0.0f;
        for (uint32_t i = 0; i < n_samples; ++i)
            self->output[i] = self->input[i] * output_gain;
        return;
    }

    /* Gentler than the previous stage: most of the grit comes from the curve,
     * not from brute input gain. */
    const float drive_gain = 1.0f + 1.5f * drive;
    const float negative_gain = 1.0f - 0.85f * warmth;
    /* Reach the coloured signal by drive 0.5 so low settings still impart
     * tube colour; Drive above that mainly increases saturation. */
    const float blend = drive > 0.5f ? 1.0f : 2.0f * drive;

    /* Warmth rolls the wet signal from ~18 kHz (nearly open) to ~1.8 kHz.
     * Computed once per block, not per sample. */
    const float cutoff = 18000.0f * expf(-2.3026f * warmth);
    const float lp_a = 1.0f - expf(-2.0f * 3.14159265f * cutoff / self->rate);

    for (uint32_t i = 0; i < n_samples; ++i) {
        const float dry = self->input[i];

        /* Asymmetry adds the small even harmonics associated with tube gear. */
        float shaped_in = dry * drive_gain;
        if (shaped_in < 0.0f) shaped_in *= negative_gain;
        const float shaped = shape_sample(shaped_in);

        const float dc_out = shaped - self->dc_x + self->dc_r * self->dc_y;
        self->dc_x = shaped;
        self->dc_y = dc_out;

        /* Tube-style soft compression: the envelope is gently pulled toward a
         * fixed operating level. Loud passages come down, quiet passages come
         * up a little, giving the "glue" of studio tube gear without a hard
         * threshold or audible pumping. */
        const float mag = fabsf(dc_out);
        const float coef = mag > self->env ? self->attack_coef
                                           : self->release_coef;
        self->env += coef * (mag - self->env);
        float comp = 1.0f + 3.0f * warmth * (0.5f - self->env);
        if (comp < 0.40f) comp = 0.40f;
        if (comp > 1.70f) comp = 1.70f;

        self->lp_y += lp_a * (dc_out * comp - self->lp_y);
        const float blended = dry + blend * (self->lp_y - dry);
        self->output[i] = blended * output_gain;
    }
}

static void cleanup(LV2_Handle instance) { free(instance); }

static const LV2_Descriptor descriptor = {
    .URI = "https://grumpydog.dev/plugins/tubeamp",
    .instantiate = instantiate,
    .connect_port = connect_port,
    .activate = NULL,
    .run = run,
    .deactivate = NULL,
    .cleanup = cleanup,
    .extension_data = NULL
};

const LV2_Descriptor *lv2_descriptor(uint32_t index) {
    return index == 0 ? &descriptor : NULL;
}
