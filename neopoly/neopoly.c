/*
 * neopoly — an 8-voice analog-style LV2 instrument.
 *
 * Two oscillators (sine, square, saw, triangle), a resonant ladder filter,
 * separate amp/filter ADSRs, a global LFO, and velocity modulation. The audio
 * thread does not allocate, lock, or call into the host.
 */

#include <lv2/core/lv2.h>
#include <lv2/atom/atom.h>
#include <lv2/atom/util.h>
#include <lv2/midi/midi.h>
#include <lv2/urid/urid.h>

#include <math.h>
#include <stdbool.h>
#include <stdint.h>
#include <stdlib.h>
#include <string.h>

#ifndef M_PI
#define M_PI 3.14159265358979323846
#endif

#define NW_MAX_VOICES 8u
#define NW_VOICE_MASK ((1u << NW_MAX_VOICES) - 1u)
#define NW_SINE_SIZE 4096u
#define NW_SINE_MASK (NW_SINE_SIZE - 1u)

typedef enum {
    NW_PORT_MIDI_IN = 0,
    NW_PORT_OUT,
    NW_PORT_VOLUME,
    NW_PORT_OSC1_WAVE,
    NW_PORT_OSC1_LEVEL,
    NW_PORT_OSC1_DETUNE,
    NW_PORT_OSC2_WAVE,
    NW_PORT_OSC2_LEVEL,
    NW_PORT_OSC2_DETUNE,
    NW_PORT_OSC_MIX,
    NW_PORT_CUTOFF,
    NW_PORT_RESONANCE,
    NW_PORT_FILTER_ENV,
    NW_PORT_KEY_TRACK,
    NW_PORT_AMP_ATTACK,
    NW_PORT_AMP_DECAY,
    NW_PORT_AMP_SUSTAIN,
    NW_PORT_AMP_RELEASE,
    NW_PORT_FILTER_ATTACK,
    NW_PORT_FILTER_DECAY,
    NW_PORT_FILTER_SUSTAIN,
    NW_PORT_FILTER_RELEASE,
    NW_PORT_LFO_RATE,
    NW_PORT_LFO_DEPTH,
    NW_PORT_LFO_TARGET,
    NW_PORT_VEL_TO_AMP,
    NW_PORT_VEL_TO_FILTER,
    NW_PORT_COUNT
} NwPort;

typedef enum {
    ENV_IDLE = 0,
    ENV_ATTACK,
    ENV_DECAY,
    ENV_SUSTAIN,
    ENV_RELEASE
} EnvState;

typedef enum {
    LFO_FILTER = 0,
    LFO_PITCH,
    LFO_AMP
} LfoTarget;

typedef struct {
    double phase1;
    double phase2;
    double inc1;
    double inc2;

    uint8_t note;
    float velocity;
    float amp_target;

    EnvState amp_state;
    EnvState filter_state;
    float amp_level;
    float filter_level;

    float filter_base_a;
    float filter_state4[4];

    uint32_t birth;
} NwVoice;

typedef struct {
    const LV2_Atom_Sequence* midi_in;
    float* out;

    const float* volume;
    const float* osc1_wave;
    const float* osc1_level;
    const float* osc1_detune;
    const float* osc2_wave;
    const float* osc2_level;
    const float* osc2_detune;
    const float* osc_mix;
    const float* cutoff;
    const float* resonance;
    const float* filter_env;
    const float* key_track;
    const float* amp_attack;
    const float* amp_decay;
    const float* amp_sustain;
    const float* amp_release;
    const float* filter_attack;
    const float* filter_decay;
    const float* filter_sustain;
    const float* filter_release;
    const float* lfo_rate;
    const float* lfo_depth;
    const float* lfo_target;
    const float* vel_to_amp;
    const float* vel_to_filter;

    LV2_URID_Map* urid_map;
    LV2_URID midi_event;

    double sample_rate;
    double lfo_phase;

    NwVoice voices[NW_MAX_VOICES];
    uint32_t active_mask;
    uint32_t birth_counter;

    float sine[NW_SINE_SIZE];
} Neopoly;

/* --- Small helpers ------------------------------------------------------- */

static inline int mask_first(uint32_t mask) {
    return __builtin_ctz(mask);
}

static inline float clampf(float x, float lo, float hi) {
    return x < lo ? lo : (x > hi ? hi : x);
}

static inline float sine_from_phase(const float* table, double phase) {
    double pos = (phase - (double)(long)phase) * (double)NW_SINE_SIZE;
    if (pos < 0.0) pos += (double)NW_SINE_SIZE;
    uint32_t i = (uint32_t)pos & NW_SINE_MASK;
    float frac = (float)(pos - (double)(uint32_t)pos);
    return table[i] + frac * (table[(i + 1u) & NW_SINE_MASK] - table[i]);
}

/* Polynomial BLEP residual. It softens the step in square/saw waves without
 * any per-sample division or host calls. */
static inline float poly_blep(float t, float dt) {
    if (dt <= 0.0f || dt >= 0.5f) return 0.0f;
    if (t < dt) {
        t /= dt;
        return t + t - t * t - 1.0f;
    }
    if (t > 1.0f - dt) {
        t = (t - 1.0f) / dt;
        return t * t + t + t + 1.0f;
    }
    return 0.0f;
}

static inline float wave_sample(int wave, double phase, double inc,
                                const float* sine_table) {
    const float t = (float)phase;
    const float dt = (float)inc;

    switch (wave) {
        case 1: { /* square */
            float x = t < 0.5f ? 1.0f : -1.0f;
            x += poly_blep(t, dt);
            float wrapped = t + 0.5f;
            if (wrapped >= 1.0f) wrapped -= 1.0f;
            x -= poly_blep(wrapped, dt);
            return x;
        }
        case 2: /* saw */
            return (2.0f * t - 1.0f) - poly_blep(t, dt);
        case 3: /* triangle */
            return 1.0f - 4.0f * fabsf(t - 0.5f);
        case 0: /* sine */
        default:
            return sine_from_phase(sine_table, phase);
    }
}

static inline float fast_tanh_audio(float x) {
    const float ax = fabsf(x);
    if (ax >= 3.0f) return x > 0.0f ? 1.0f : -1.0f;
    const float x2 = x * x;
    return x * (27.0f + x2) / (27.0f + 9.0f * x2);
}

static inline float envelope_coefficient(float seconds, double sample_rate) {
    float t = seconds > 0.001f ? seconds : 0.001f;
    if (t > 8.0f) t = 8.0f;
    return 1.0f - expf(-6.0f / (t * (float)sample_rate));
}

static inline void envelope_step(float* level, EnvState* state, float target,
                                 float attack_coef, float decay_coef,
                                 float release_coef, float sustain) {
    switch (*state) {
        case ENV_ATTACK:
            *level += (target - *level) * attack_coef;
            if (*level >= target - 0.0005f) {
                *level = target;
                *state = ENV_DECAY;
            }
            break;
        case ENV_DECAY:
            *level += (sustain - *level) * decay_coef;
            if (fabsf(*level - sustain) < 0.0005f) {
                *level = sustain;
                *state = ENV_SUSTAIN;
            }
            break;
        case ENV_SUSTAIN:
            *level = sustain;
            break;
        case ENV_RELEASE:
            *level += (0.0f - *level) * release_coef;
            if (*level <= 0.0005f) {
                *level = 0.0f;
                *state = ENV_IDLE;
            }
            break;
        case ENV_IDLE:
        default:
            *level = 0.0f;
            break;
    }
}

/* --- Voice management ---------------------------------------------------- */

static inline int allocate_voice(Neopoly* self) {
    uint32_t idle = (~self->active_mask) & NW_VOICE_MASK;
    if (idle) {
        const int v = mask_first(idle);
        self->active_mask |= (1u << v);
        return v;
    }

    uint32_t live = self->active_mask;
    uint32_t oldest = UINT32_MAX;
    int target = -1;
    while (live) {
        const int v = mask_first(live);
        live &= live - 1;
        if (self->voices[v].birth < oldest) {
            oldest = self->voices[v].birth;
            target = v;
        }
    }
    return target;
}

static void note_on(Neopoly* self, uint8_t note, uint8_t velocity) {
    if (note > 127) return;
    if (velocity == 0) {
        /* Treat a zero-velocity note-on as a note-off, as MIDI 1.0 recommends. */
        uint32_t live = self->active_mask;
        while (live) {
            const int v = mask_first(live);
            live &= live - 1;
            if (self->voices[v].note == note &&
                self->voices[v].amp_state != ENV_IDLE) {
                self->voices[v].amp_state = ENV_RELEASE;
                self->voices[v].filter_state = ENV_RELEASE;
            }
        }
        return;
    }

    const int v = allocate_voice(self);
    if (v < 0) return;
    NwVoice* voice = &self->voices[v];

    const double midi_hz = 440.0 * pow(2.0, ((double)note - 69.0) / 12.0);
    const double detune1 = (double)clampf(*self->osc1_detune, -50.0f, 50.0f);
    const double detune2 = (double)clampf(*self->osc2_detune, -50.0f, 50.0f);

    voice->inc1 = midi_hz * pow(2.0, detune1 / 1200.0) / self->sample_rate;
    voice->inc2 = midi_hz * pow(2.0, detune2 / 1200.0) / self->sample_rate;
    if (voice->inc1 > 0.49) voice->inc1 = 0.49;
    if (voice->inc2 > 0.49) voice->inc2 = 0.49;
    voice->phase1 = 0.0;
    voice->phase2 = 0.0;

    voice->note = note;
    voice->velocity = (float)velocity / 127.0f;
    const float vel_to_amp = clampf(*self->vel_to_amp, 0.0f, 1.0f);
    voice->amp_target = 1.0f - vel_to_amp + voice->velocity * vel_to_amp;

    voice->amp_state = ENV_ATTACK;
    voice->filter_state = ENV_ATTACK;
    voice->amp_level = 0.0f;
    voice->filter_level = 0.0f;
    for (uint32_t i = 0; i < 4; ++i) voice->filter_state4[i] = 0.0f;
    voice->birth = self->birth_counter++;
}

static void note_off(Neopoly* self, uint8_t note) {
    uint32_t live = self->active_mask;
    while (live) {
        const int v = mask_first(live);
        live &= live - 1;
        if (self->voices[v].note == note &&
            self->voices[v].amp_state != ENV_IDLE) {
            self->voices[v].amp_state = ENV_RELEASE;
            self->voices[v].filter_state = ENV_RELEASE;
        }
    }
}

static void all_notes_off(Neopoly* self) {
    uint32_t live = self->active_mask;
    while (live) {
        const int v = mask_first(live);
        live &= live - 1;
        if (self->voices[v].amp_state != ENV_IDLE) {
            self->voices[v].amp_state = ENV_RELEASE;
            self->voices[v].filter_state = ENV_RELEASE;
        }
    }
}

static void filter_base_for_voice(Neopoly* self, NwVoice* voice,
                                  float cutoff_hz, float key_track) {
    const float key = key_track * ((float)voice->note - 60.0f) / 12.0f;
    float hz = cutoff_hz * exp2f(key);
    const float ceiling = (float)self->sample_rate * 0.45f;
    if (hz < 20.0f) hz = 20.0f;
    if (hz > ceiling) hz = ceiling;
    float a = 1.0f - expf(-2.0f * (float)M_PI * hz / (float)self->sample_rate);
    if (a > 0.5f) a = 0.5f;
    voice->filter_base_a = a;
}

static inline float run_ladder(NwVoice* voice, float input, float a,
                               float feedback) {
    const float driven = fast_tanh_audio((input - feedback * voice->filter_state4[3]) * 1.25f);
    voice->filter_state4[0] += a * (driven - voice->filter_state4[0]);
    voice->filter_state4[1] += a * (voice->filter_state4[0] - voice->filter_state4[1]);
    voice->filter_state4[2] += a * (voice->filter_state4[1] - voice->filter_state4[2]);
    voice->filter_state4[3] += a * (voice->filter_state4[2] - voice->filter_state4[3]);
    return voice->filter_state4[3];
}

/* --- LV2 lifecycle ------------------------------------------------------- */

static LV2_Handle instantiate(const LV2_Descriptor* descriptor, double rate,
                              const char* path, const LV2_Feature* const* features) {
    (void)descriptor;
    (void)path;
    if (rate <= 0.0) return NULL;

    Neopoly* self = (Neopoly*)calloc(1, sizeof(Neopoly));
    if (!self) return NULL;

    self->sample_rate = rate;
    self->birth_counter = 0;
    self->active_mask = 0;

    for (uint32_t i = 0; i < NW_SINE_SIZE; ++i) {
        self->sine[i] = (float)sin(2.0 * M_PI * (double)i / (double)NW_SINE_SIZE);
    }

    for (int i = 0; features && features[i]; ++i) {
        if (!strcmp(features[i]->URI, LV2_URID__map)) {
            self->urid_map = (LV2_URID_Map*)features[i]->data;
            break;
        }
    }
    if (!self->urid_map) {
        free(self);
        return NULL;
    }
    self->midi_event = self->urid_map->map(self->urid_map->handle,
                                           LV2_MIDI__MidiEvent);
    return (LV2_Handle)self;
}

static void connect_port(LV2_Handle instance, uint32_t port, void* data) {
    if (port >= NW_PORT_COUNT) return;
    Neopoly* self = (Neopoly*)instance;
    switch ((NwPort)port) {
        case NW_PORT_MIDI_IN:     self->midi_in = (const LV2_Atom_Sequence*)data; break;
        case NW_PORT_OUT:         self->out = (float*)data; break;
        case NW_PORT_VOLUME:      self->volume = (const float*)data; break;
        case NW_PORT_OSC1_WAVE:   self->osc1_wave = (const float*)data; break;
        case NW_PORT_OSC1_LEVEL:  self->osc1_level = (const float*)data; break;
        case NW_PORT_OSC1_DETUNE: self->osc1_detune = (const float*)data; break;
        case NW_PORT_OSC2_WAVE:   self->osc2_wave = (const float*)data; break;
        case NW_PORT_OSC2_LEVEL:  self->osc2_level = (const float*)data; break;
        case NW_PORT_OSC2_DETUNE: self->osc2_detune = (const float*)data; break;
        case NW_PORT_OSC_MIX:     self->osc_mix = (const float*)data; break;
        case NW_PORT_CUTOFF:      self->cutoff = (const float*)data; break;
        case NW_PORT_RESONANCE:   self->resonance = (const float*)data; break;
        case NW_PORT_FILTER_ENV:  self->filter_env = (const float*)data; break;
        case NW_PORT_KEY_TRACK:   self->key_track = (const float*)data; break;
        case NW_PORT_AMP_ATTACK:  self->amp_attack = (const float*)data; break;
        case NW_PORT_AMP_DECAY:   self->amp_decay = (const float*)data; break;
        case NW_PORT_AMP_SUSTAIN: self->amp_sustain = (const float*)data; break;
        case NW_PORT_AMP_RELEASE: self->amp_release = (const float*)data; break;
        case NW_PORT_FILTER_ATTACK:  self->filter_attack = (const float*)data; break;
        case NW_PORT_FILTER_DECAY:   self->filter_decay = (const float*)data; break;
        case NW_PORT_FILTER_SUSTAIN: self->filter_sustain = (const float*)data; break;
        case NW_PORT_FILTER_RELEASE: self->filter_release = (const float*)data; break;
        case NW_PORT_LFO_RATE:   self->lfo_rate = (const float*)data; break;
        case NW_PORT_LFO_DEPTH:  self->lfo_depth = (const float*)data; break;
        case NW_PORT_LFO_TARGET: self->lfo_target = (const float*)data; break;
        case NW_PORT_VEL_TO_AMP:    self->vel_to_amp = (const float*)data; break;
        case NW_PORT_VEL_TO_FILTER: self->vel_to_filter = (const float*)data; break;
        case NW_PORT_COUNT: break;
    }
}

static void activate(LV2_Handle instance) {
    ((Neopoly*)instance)->lfo_phase = 0.0;
}

static void run(LV2_Handle instance, uint32_t n_samples) {
    Neopoly* self = (Neopoly*)instance;
    if (!self->out || !self->midi_in) return;

    const double sr = self->sample_rate;
    const int wave1 = (int)floorf(*self->osc1_wave + 0.5f);
    const int wave2 = (int)floorf(*self->osc2_wave + 0.5f);
    const float level1 = clampf(*self->osc1_level, 0.0f, 1.0f);
    const float level2 = clampf(*self->osc2_level, 0.0f, 1.0f);
    const float mix = clampf(*self->osc_mix, 0.0f, 1.0f);
    const float cutoff = clampf(*self->cutoff, 20.0f, 18000.0f);
    const float feedback = clampf(*self->resonance, 0.0f, 0.95f) * 3.2f;
    const float filter_env_amount = clampf(*self->filter_env, 0.0f, 1.0f);
    const float key_track = clampf(*self->key_track, 0.0f, 1.0f);
    const float vel_to_filter = clampf(*self->vel_to_filter, 0.0f, 1.0f);
    const int lfo_target = (int)floorf(*self->lfo_target + 0.5f);
    const float lfo_depth = clampf(*self->lfo_depth, 0.0f, 1.0f);
    const float lfo_rate = clampf(*self->lfo_rate, 0.05f, 20.0f);
    const float lfo_inc = lfo_rate / (float)sr;

    const float amp_attack = envelope_coefficient(*self->amp_attack, sr);
    const float amp_decay = envelope_coefficient(*self->amp_decay, sr);
    const float amp_release = envelope_coefficient(*self->amp_release, sr);
    const float filter_attack = envelope_coefficient(*self->filter_attack, sr);
    const float filter_decay = envelope_coefficient(*self->filter_decay, sr);
    const float filter_release = envelope_coefficient(*self->filter_release, sr);
    const float amp_sustain = clampf(*self->amp_sustain, 0.0f, 1.0f);
    const float filter_sustain = clampf(*self->filter_sustain, 0.0f, 1.0f);

    uint32_t live = self->active_mask;
    while (live) {
        const int v = mask_first(live);
        live &= live - 1;
        filter_base_for_voice(self, &self->voices[v], cutoff, key_track);
    }

    const int active_count = __builtin_popcount(self->active_mask);
    const float voice_scale = clampf(*self->volume, 0.0f, 1.0f) * 0.8f /
                              sqrtf((float)(active_count > 1 ? active_count : 1));

    const LV2_Atom_Event* ev = lv2_atom_sequence_begin(&self->midi_in->body);
    for (uint32_t i = 0; i < n_samples; ++i) {
        while (!lv2_atom_sequence_is_end(&self->midi_in->body,
                                         self->midi_in->atom.size, ev) &&
               ev->time.frames <= i) {
            if (ev->body.type == self->midi_event && ev->body.size >= 3) {
                const uint8_t* msg = (const uint8_t*)(ev + 1);
                const uint8_t status = msg[0] & 0xf0u;
                if (status == 0x90u && msg[2] > 0) {
                    note_on(self, msg[1], msg[2]);
                } else if (status == 0x80u ||
                           (status == 0x90u && msg[2] == 0)) {
                    note_off(self, msg[1]);
                } else if (status == 0xb0u &&
                           (msg[1] == 120 || msg[1] == 123)) {
                    all_notes_off(self);
                }
            }
            ev = lv2_atom_sequence_next(ev);
        }

        self->lfo_phase += lfo_inc;
        if (self->lfo_phase >= 1.0) self->lfo_phase -= 1.0;
        const float lfo = sine_from_phase(self->sine, self->lfo_phase) * 0.5f;

        float accumulator = 0.0f;
        live = self->active_mask;
        while (live) {
            const int v = mask_first(live);
            live &= live - 1;
            NwVoice* voice = &self->voices[v];

            envelope_step(&voice->amp_level, &voice->amp_state,
                          voice->amp_target, amp_attack, amp_decay,
                          amp_release, amp_sustain);
            envelope_step(&voice->filter_level, &voice->filter_state,
                          1.0f, filter_attack, filter_decay,
                          filter_release, filter_sustain);

            if (voice->amp_state == ENV_IDLE) {
                self->active_mask &= ~(1u << v);
                continue;
            }

            const float filter_env = voice->filter_level * voice->filter_level;
            const float velocity_filter =
                1.0f - vel_to_filter + voice->velocity * vel_to_filter;

            float pitch_factor = 1.0f;
            float amp_factor = 1.0f;
            float filter_lfo = 0.0f;
            if (lfo_target == LFO_PITCH) {
                pitch_factor = 1.0f + lfo * lfo_depth * 0.04f;
            } else if (lfo_target == LFO_AMP) {
                amp_factor = 1.0f + lfo * lfo_depth * 0.8f;
                if (amp_factor < 0.0f) amp_factor = 0.0f;
            } else {
                filter_lfo = lfo * lfo_depth * 0.25f;
            }

            voice->phase1 += voice->inc1 * pitch_factor;
            voice->phase2 += voice->inc2 * pitch_factor;
            if (voice->phase1 >= 1.0) voice->phase1 -= 1.0;
            if (voice->phase2 >= 1.0) voice->phase2 -= 1.0;

            const float osc1 = wave_sample(wave1, voice->phase1,
                                           voice->inc1, self->sine) * level1;
            const float osc2 = wave_sample(wave2, voice->phase2,
                                           voice->inc2, self->sine) * level2;
            const float mixed = osc1 * (1.0f - mix) + osc2 * mix;

            float a = voice->filter_base_a +
                      (0.5f - voice->filter_base_a) * filter_env *
                          filter_env_amount * velocity_filter +
                      filter_lfo;
            a = clampf(a, 0.004f, 0.5f);

            const float enveloped = mixed * voice->amp_level * amp_factor;
            accumulator += run_ladder(voice, enveloped, a, feedback);
        }

        self->out[i] = fast_tanh_audio(accumulator * voice_scale);
    }
}

static void cleanup(LV2_Handle instance) {
    free(instance);
}

static const LV2_Descriptor descriptor = {
    .URI = "urn:neowave:plugins:neopoly",
    .instantiate = instantiate,
    .connect_port = connect_port,
    .activate = activate,
    .run = run,
    .deactivate = NULL,
    .cleanup = cleanup,
    .extension_data = NULL
};

LV2_SYMBOL_EXPORT const LV2_Descriptor* lv2_descriptor(uint32_t index) {
    return index == 0 ? &descriptor : NULL;
}
