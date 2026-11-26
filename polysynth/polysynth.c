/* #include <lv2/core/lv2.h>
#include <lv2/atom/atom.h>
#include <lv2/atom/util.h>
#include <lv2/midi/midi.h>
#include <lv2/urid/urid.h>
#include <math.h>
#include <stdlib.h>
#include <stdint.h>
#include <stdbool.h>
#include <string.h>

#ifndef M_PI
#    define M_PI 3.14159265358979323846
#endif

#define MAX_VOICES 16

typedef enum {
    ADSR_IDLE,
    ADSR_ATTACK,
    ADSR_DECAY,
    ADSR_SUSTAIN,
    ADSR_RELEASE
} EnvelopeState;

typedef struct {
    LV2_URID midi_Event;
} SynthURIs;

typedef struct {
    double osc1_phase;
    double osc2_phase;
    double osc_freq;
    uint8_t note_id;

    // Volume Envelope
    EnvelopeState env_state;
    float env_level;

    // Filter Envelope State
    EnvelopeState filt_env_state;
    float filt_env_level;

    // Polyphonic Filter memories per voice
    float filter_state[4];
} SynthVoice;

typedef struct {
    // Port buffers
    const LV2_Atom_Sequence* midi_in;
    float* output;
    const float* volume;
    const float* lfo_speed;
    const float* cutoff;
    const float* waveform;
    const float* lfo_amount;
    const float* waveform_osc2;
    const float* attack;
    const float* decay;
    const float* sustain;
    const float* release;
    const float* osc1_level;
    const float* osc2_level;
    const float* mix_mode;
    const float* resonance;
    // Filter Env Ports
    const float* f_attack;
    const float* f_decay;
    const float* f_sustain;
    const float* f_env_amount;

    // Features
    LV2_URID_Map* urid_map;
    SynthURIs     uris;

    // Synth State
    double sample_rate;
    SynthVoice voices[MAX_VOICES];
    int active_voice_count;

    // Global LFO Oscillator
    double lfo_phase;
} GrumpyPolysynth;

static LV2_Handle instantiate(const LV2_Descriptor* desc, double rate, const char* path, const LV2_Feature* const* features) {
    GrumpyPolysynth* self = (GrumpyPolysynth*)calloc(1, sizeof(GrumpyPolysynth));
    if (!self) return NULL;

    self->sample_rate = rate;
    self->lfo_phase   = 0.0;
    self->active_voice_count = 0;

    for (int i = 0; i < MAX_VOICES; i++) {
        self->voices[i].osc1_phase = 0.0;
        self->voices[i].osc2_phase = 0.0;
        self->voices[i].env_state = ADSR_IDLE;
        self->voices[i].env_level = 0.0f;
        self->voices[i].filt_env_state = ADSR_IDLE;
        self->voices[i].filt_env_level = 0.0f;
        for (int f = 0; f < 4; f++) self->voices[i].filter_state[f] = 0.0f;
    }

    for (int i = 0; features[i]; ++i) {
        if (!strcmp(features[i]->URI, LV2_URID__map)) {
            self->urid_map = (LV2_URID_Map*)features[i]->data;
            break;
        }
    }

    if (!self->urid_map) {
        free(self);
        return NULL;
    }

    self->uris.midi_Event = self->urid_map->map(self->urid_map->handle, LV2_MIDI__MidiEvent);
    return (LV2_Handle)self;
}

static void connect_port(LV2_Handle instance, uint32_t port, void* data) {
    GrumpyPolysynth* self = (GrumpyPolysynth*)instance;
    switch (port) {
        case 0:  self->midi_in       = (const LV2_Atom_Sequence*)data; break;
        case 1:  self->output        = (float*)data; break;
        case 2:  self->volume        = (const float*)data; break;
        case 3:  self->lfo_speed     = (const float*)data; break;
        case 4:  self->cutoff        = (const float*)data; break;
        case 5:  self->waveform      = (const float*)data; break;
        case 6:  self->lfo_amount    = (const float*)data; break;
        case 7:  self->waveform_osc2 = (const float*)data; break;
        case 8:  self->attack        = (const float*)data; break;
        case 9:  self->decay         = (const float*)data; break;
        case 10: self->sustain       = (const float*)data; break;
        case 11: self->release       = (const float*)data; break;
        case 12: self->osc1_level    = (const float*)data; break;
        case 13: self->osc2_level    = (const float*)data; break;
        case 14: self->mix_mode      = (const float*)data; break;
        case 15: self->resonance     = (const float*)data; break;
        case 16: self->f_attack      = (const float*)data; break;
        case 17: self->f_decay       = (const float*)data; break;
        case 18: self->f_sustain     = (const float*)data; break;
        case 19: self->f_env_amount  = (const float*)data; break;
    }
}

static inline float render_waveform(int selection, double phase) {
    switch (selection) {
        case 1: return sin(phase * 2.0 * M_PI);
        case 2: return (phase < 0.5) ? 1.0f : -1.0f;
        case 3: return (phase * 2.0) - 1.0;
        default: return 0.0f;
    }
}

static void run(LV2_Handle instance, uint32_t n_samples) {
    GrumpyPolysynth* self = (GrumpyPolysynth*)instance;
    if (!self->output) return;

    // Capture raw control port values
    float vol = *self->volume;
    double lfo_incr = *self->lfo_speed / self->sample_rate;
    float base_cutoff = *self->cutoff;
    int wave1_sel = (int)(*self->waveform + 0.5f);
    int wave2_sel = (int)(*self->waveform_osc2 + 0.5f);
    float lfo_amt = *self->lfo_amount;

    float o1_lev = *self->osc1_level;
    float o2_lev = *self->osc2_level;
    int mix_md = (int)(*self->mix_mode + 0.5f);
    float res_q = *self->resonance;
    float filt_env_amt = *self->f_env_amount;

    // --- TIME SCALING CONFIGURATIONS ---
    float att_time  = *self->attack * 0.5f;       
    float dec_time  = *self->decay * 2.0f;        
    float sus_level = *self->sustain;             
    float rel_time  = *self->release * 0.5f;      

    float f_att_time = *self->f_attack * 0.5f;
    float f_dec_time = *self->f_decay * 2.0f;
    float f_sus_level = *self->f_sustain;

    // Clamp limits to prevent denormals, infinity, or division-by-zero crashes
    if (att_time < 0.001f)  att_time = 0.001f;
    if (dec_time < 0.001f)  dec_time = 0.001f;
    if (rel_time < 0.001f)  rel_time = 0.001f;
    if (sus_level < 0.0f)   sus_level = 0.0f;
    if (sus_level > 1.0f)   sus_level = 1.0f;

    if (f_att_time < 0.001f) f_att_time = 0.001f;
    if (f_dec_time < 0.001f) f_dec_time = 0.001f;
    if (f_sus_level < 0.0f)  f_sus_level = 0.0f;
    if (f_sus_level > 1.0f)  f_sus_level = 1.0f;

    // --- ENVELOPE DELTA GENERATION ---
    // Attack phase targets 1.0f from 0.0f over att_time
    float amp_att_inc = 1.0f / (att_time * self->sample_rate);
    // Decay phase scales delta based on remaining distance to the target sustain floor
    float amp_dec_inc = (1.0f - sus_level) / (dec_time * self->sample_rate);
    // Release phase scales delta based on dropping from standard sustain floor down to 0.0f
    float amp_rel_inc = (sus_level > 0.001f) ? (sus_level / (rel_time * self->sample_rate)) : (1.0f / (rel_time * self->sample_rate));

    // Filter equivalents
    float filt_att_inc = 1.0f / (f_att_time * self->sample_rate);
    float filt_dec_inc = (1.0f - f_sus_level) / (f_dec_time * self->sample_rate);
    float filt_rel_inc = (f_sus_level > 0.001f) ? (f_sus_level / (rel_time * self->sample_rate)) : (1.0f / (rel_time * self->sample_rate));

    float poly_gain_scalar = vol / (float)MAX_VOICES;
    const LV2_Atom_Event* ev = lv2_atom_sequence_begin(&(self->midi_in)->body);

    for (uint32_t i = 0; i < n_samples; ++i) {
        
        while (!lv2_atom_sequence_is_end(&(self->midi_in)->body, self->midi_in->atom.size, ev)) {
            if (ev->time.frames > i) {
                break;
            }

            if (ev->body.type == self->uris.midi_Event) {
                const uint8_t* const msg = (const uint8_t*)(ev + 1);
                uint8_t status  = msg[0] & 0xF0;
                if (msg[0] > 0x7F) { 
                    uint8_t note_id = msg[1];
                    uint8_t vel     = msg[2];

                    if (status == 0x90 && vel > 0) { // Note On
                        if (self->active_voice_count == 0) {
                            self->lfo_phase = 0.0;
                        }

                        int target_voice = -1;
                        for (int v = 0; v < MAX_VOICES; v++) {
                            if (self->voices[v].env_state == ADSR_IDLE) {
                                target_voice = v;
                                break;
                            }
                        }
                        
                        if (target_voice == -1) target_voice = 0; // Simple voice stealing fallback
                        else self->active_voice_count++;

                        self->voices[target_voice].note_id = note_id;
                        self->voices[target_voice].osc_freq = 440.0 * pow(2.0, (note_id - 69) / 12.0);
                        
                        self->voices[target_voice].osc1_phase = 0.0;
                        self->voices[target_voice].osc2_phase = 0.0;
                        
                        // Clean reset of raw tracking parameters to guarantee clickless, predictable onset curves
                        self->voices[target_voice].env_level = 0.0f;
                        self->voices[target_voice].filt_env_level = 0.0f;
                        self->voices[target_voice].env_state = ADSR_ATTACK;
                        self->voices[target_voice].filt_env_state = ADSR_ATTACK;
                        
                        for(int f=0; f<4; f++) self->voices[target_voice].filter_state[f] = 0.0f;
                    } 
                    else if (status == 0x80 || (status == 0x90 && vel == 0)) { // Note Off
                        for (int v = 0; v < MAX_VOICES; v++) {
                            if (self->voices[v].env_state != ADSR_IDLE && self->voices[v].note_id == note_id) {
                                self->voices[v].env_state = ADSR_RELEASE;
                                self->voices[v].filt_env_state = ADSR_RELEASE;
                            }
                        }
                    }
                }
            }
            ev = lv2_atom_sequence_next(ev);
        }

        // Global Bipolar LFO Advance
        self->lfo_phase += lfo_incr;
        if (self->lfo_phase >= 1.0) self->lfo_phase -= 1.0;
        float lfo_val = sin(self->lfo_phase * 2.0 * M_PI) * 0.5f; 

        float output_accumulator = 0.0f;

for (int v = 0; v < MAX_VOICES; v++) {
            if (self->voices[v].env_state == ADSR_IDLE) continue;

            // --- 1. AMPLITUDE ENVELOPE STATE MACHINE ---
            switch (self->voices[v].env_state) {
                case ADSR_ATTACK:
                    self->voices[v].env_level += amp_att_inc;
                    if (self->voices[v].env_level >= 1.0f) {
                        self->voices[v].env_level = 1.0f;
                        self->voices[v].env_state = ADSR_DECAY;
                    }
                    break;
                case ADSR_DECAY:
                    if (self->voices[v].env_level > sus_level) {
                        self->voices[v].env_level -= amp_dec_inc;
                        if (self->voices[v].env_level <= sus_level) {
                            self->voices[v].env_level = sus_level;
                            self->voices[v].env_state = ADSR_SUSTAIN;
                        }
                    } else {
                        self->voices[v].env_level = sus_level;
                        self->voices[v].env_state = ADSR_SUSTAIN;
                    }
                    break;
                case ADSR_SUSTAIN:
                    self->voices[v].env_level = sus_level;
                    break;
                case ADSR_RELEASE:
                    self->voices[v].env_level -= amp_rel_inc;
                    if (self->voices[v].env_level <= 0.0f) {
                        self->voices[v].env_level = 0.0f;
                        self->voices[v].env_state = ADSR_IDLE;
                        self->voices[v].filt_env_state = ADSR_IDLE;
                        self->active_voice_count--;
                        if (self->active_voice_count < 0) self->active_voice_count = 0;
                        continue; 
                    }
                    break;
                default: break;
            }

            // --- 2. FILTER ENVELOPE STATE MACHINE ---
            switch (self->voices[v].filt_env_state) {
                case ADSR_ATTACK:
                    self->voices[v].filt_env_level += filt_att_inc;
                    if (self->voices[v].filt_env_level >= 1.0f) {
                        self->voices[v].filt_env_level = 1.0f;
                        self->voices[v].filt_env_state = ADSR_DECAY;
                    }
                    break;
                case ADSR_DECAY:
                    if (self->voices[v].filt_env_level > f_sus_level) {
                        self->voices[v].filt_env_level -= filt_dec_inc;
                        if (self->voices[v].filt_env_level <= f_sus_level) {
                            self->voices[v].filt_env_level = f_sus_level;
                            self->voices[v].filt_env_state = ADSR_SUSTAIN;
                        }
                    } else {
                        self->voices[v].filt_env_level = f_sus_level;
                        self->voices[v].filt_env_state = ADSR_SUSTAIN;
                    }
                    break;
                case ADSR_SUSTAIN:
                    self->voices[v].filt_env_level = f_sus_level;
                    break;
                case ADSR_RELEASE:
                    self->voices[v].filt_env_level -= filt_rel_inc;
                    if (self->voices[v].filt_env_level <= 0.0f) {
                        self->voices[v].filt_env_level = 0.0f;
                    }
                    break;
                default: break;
            }

            // --- 3. WAVE SHAPING FOR PUNCH (EXPO MAPPING) ---
            // Cubing the linear envelope maps it to an aggressive analog-style curve.
            // This provides an instantaneous, punchy transient perfect for staccato bass.
            float target_filt_env = self->voices[v].filt_env_level;
            float snappy_filt_env = target_filt_env * target_filt_env * target_filt_env;

            // Drive Oscillators
            double phase_incr = self->voices[v].osc_freq / self->sample_rate;
            self->voices[v].osc1_phase += phase_incr;
            if (self->voices[v].osc1_phase >= 1.0) self->voices[v].osc1_phase -= 1.0;
            self->voices[v].osc2_phase += phase_incr;
            if (self->voices[v].osc2_phase >= 1.0) self->voices[v].osc2_phase -= 1.0;

            float sample_osc1 = render_waveform(wave1_sel, self->voices[v].osc1_phase) * o1_lev;
            float sample_osc2 = render_waveform(wave2_sel, self->voices[v].osc2_phase) * o2_lev;

            float raw_voice_mix = 0.0f;
            if (mix_md == 0)      raw_voice_mix = sample_osc1 + sample_osc2;
            else if (mix_md == 1) raw_voice_mix = sample_osc1 - sample_osc2;
            else                  raw_voice_mix = sample_osc1 * sample_osc2 * 2.0f;

            float fully_shaped_voice = raw_voice_mix * self->voices[v].env_level;

            // --- 4. ADDITIVE CUTOFF MODULATION ARCHITECTURE ---
            // Envelope modulation is now purely additive. It sweeps predictably regardless 
            // of where the base cutoff knob is positioned, safely hard-clamping at the limits.
            float dynamic_cutoff = base_cutoff + 
                                   (lfo_val * lfo_amt * 0.15f) + 
                                   (snappy_filt_env * filt_env_amt * 0.5f);

            if (dynamic_cutoff < 0.005f) dynamic_cutoff = 0.005f;
            if (dynamic_cutoff > 0.550f) dynamic_cutoff = 0.550f;

            // --- 5. NON-LINEAR FILTER LOOP SATURATION (THE GROWL) ---
            // We pass the feedback loop through a lightweight soft clipper (tanhf approximation).
            // When resonance (res_q) is driven hard, this clips the poles, introducing warm 
            // odd harmonics that transform a "whistle" into an authentic analog "growl."
            float raw_feedback = fully_shaped_voice - (res_q * 4.0f * self->voices[v].filter_state[3]);
            
            // Fast, performance-conscious soft-clipper approximation for your DSP loop
            float resonance_feedback = tanhf(raw_feedback);

            // 4-Pole Ladder filter stage updates
            self->voices[v].filter_state[0] += dynamic_cutoff * (resonance_feedback - self->voices[v].filter_state[0]);
            self->voices[v].filter_state[1] += dynamic_cutoff * (self->voices[v].filter_state[0] - self->voices[v].filter_state[1]);
            self->voices[v].filter_state[2] += dynamic_cutoff * (self->voices[v].filter_state[1] - self->voices[v].filter_state[2]);
            self->voices[v].filter_state[3] += dynamic_cutoff * (self->voices[v].filter_state[2] - self->voices[v].filter_state[3]);

            output_accumulator += self->voices[v].filter_state[3];
        }

        self->output[i] = output_accumulator * poly_gain_scalar;
    }
}

static void cleanup(LV2_Handle instance) {
    free(instance);
}

static const LV2_Descriptor descriptor = {
    .URI = "https://grumpydog.dev/plugins/polysynth",
    .instantiate = instantiate,
    .connect_port = connect_port,
    .activate = NULL,
    .run = run,
    .deactivate = NULL,
    .cleanup = cleanup,
    .extension_data = NULL
};

LV2_SYMBOL_EXPORT const LV2_Descriptor* lv2_descriptor(uint32_t index) {
    return (index == 0) ? &descriptor : NULL;
}

*/

#include <lv2/core/lv2.h>
#include <lv2/atom/atom.h>
#include <lv2/atom/util.h>
#include <lv2/midi/midi.h>
#include <lv2/urid/urid.h>
#include <math.h>
#include <stdlib.h>
#include <stdint.h>
#include <stdbool.h>
#include <string.h>

#ifndef M_PI
#    define M_PI 3.14159265358979323846
#endif

#define MAX_VOICES 16
#define SINE_TABLE_SIZE 4096u
#define SINE_TABLE_MASK (SINE_TABLE_SIZE - 1u)

typedef enum {
    ADSR_IDLE,
    ADSR_ATTACK,
    ADSR_DECAY,
    ADSR_SUSTAIN,
    ADSR_RELEASE
} EnvelopeState;

typedef struct {
    LV2_URID midi_Event;
} SynthURIs;

typedef struct {
    double osc1_phase;
    double phase_inc;      /* precomputed at note-on / glide update */
    double osc_freq;
    uint8_t note_id;

    // Volume Envelope State
    EnvelopeState env_state;
    float env_level;

    // Filter Envelope State
    EnvelopeState filt_env_state;
    float filt_env_level;

    // Polyphonic Filter memories per voice
    float filter_state[4];

    // Voice stealing: lower birth = older voice
    uint32_t voice_birth;

    // Portamento / glide
    double glide_target_freq;
    double glide_current_freq;
    bool   glide_active;

    // Noise state (per-voice white noise)
    uint32_t noise_seed;

    // Normalized velocity (0..1) from note-on
    float vel_norm;

    // Attack target for amplitude envelope (velocity-scaled)
    float amp_target;
} SynthVoice;

typedef struct {
    // Port buffers
    const LV2_Atom_Sequence* midi_in;
    float* output;
    const float* volume;
    const float* lfo_speed;
    const float* cutoff;
    const float* waveform;
    const float* lfo_amount;
    const float* waveform_osc2;
    const float* attack;
    const float* decay;
    const float* sustain;
    const float* release;
    const float* osc1_level;
    const float* osc2_level;
    const float* mix_mode;
    const float* resonance;
    // Filter Env Ports
    const float* f_attack;
    const float* f_decay;
    const float* f_sustain;
    const float* f_env_amount;
    const float* portamento_mode;
    const float* glide_time;
    const float* pulse_width;
    const float* vel_to_amp;
    const float* vel_to_filter;
    const float* unison_voices;
    const float* unison_spread;

    // Features
    LV2_URID_Map* urid_map;
    SynthURIs     uris;

    // Synth State
    double sample_rate;
    SynthVoice voices[MAX_VOICES];
    int active_voice_count;
    uint32_t active_mask;       // bit per live voice; no full 16-slot scan
    uint32_t voice_counter;
    int    last_note;           // -1 = none, for legato detection

    // Shared sine lookup table (linear interpolation, ~1e-7 max error)
    float sine_table[SINE_TABLE_SIZE];

    // Global LFO Oscillator
    double lfo_phase;
} GrumpyPolysynth;

/* --- DECOUPLED MODULES --- */

/* Band-limited-enough sine from a 4096-entry table with linear interpolation.
 * Used for both oscillator sine and the global LFO; no libm call per sample. */
static inline float sine_from_phase(const float* table, double phase) {
    double pos = phase * (double)SINE_TABLE_SIZE;
    uint32_t i = (uint32_t)pos & SINE_TABLE_MASK;
    float frac = (float)(pos - (double)(uint32_t)pos);
    float a = table[i];
    float b = table[(i + 1u) & SINE_TABLE_MASK];
    return a + frac * (b - a);
}

/* Rational tanh approximation, clamped where it would leave [-1, 1].
 * Matches tanhf() to well below the noise floor in the audio range. */
static inline float fast_tanh_audio(float x) {
    float ax = fabsf(x);
    if (ax >= 3.0f) return (x > 0.0f) ? 1.0f : -1.0f;
    float x2 = x * x;
    return x * (27.0f + x2) / (27.0f + 9.0f * x2);
}

/* Active-voice bitmask helpers (avoids scanning all MAX_VOICES slots). */
static inline void voice_mask_set(uint32_t* mask, int v) {
    *mask |= (1u << v);
}
static inline void voice_mask_clear(uint32_t* mask, int v) {
    *mask &= ~(1u << v);
}
static inline int voice_mask_first(uint32_t mask) {
    return __builtin_ctz(mask);  /* caller guarantees mask != 0 */
}

/**
 * Module: Waveform Renderer
 */
static inline float render_waveform(int selection, double phase, float pulse_width,
                                    const float* sine_table) {
    if (pulse_width < 0.01f) pulse_width = 0.01f;
    if (pulse_width > 0.99f) pulse_width = 0.99f;

    switch (selection) {
        case 1: return sine_from_phase(sine_table, phase);                      // Sine
        case 2: return (phase < pulse_width) ? 1.0f : -1.0f;                    // Square (PWM)
        case 3: return (phase * 2.0) - 1.0;                                      // Sawtooth
        case 4: {                                                                // Triangle
            float t = (float)(phase * 2.0);
            return 2.0f * fabsf(t - 1.0f) - 1.0f;
        }
        default: return 0.0f;
    }
}

/**
 * Module: Envelope Engine
 * Advances tracking internal state machines for a single polyphonic voice.
 */
static inline void voice_update_envelopes(SynthVoice* voice, 
                                          float amp_att_coef, float amp_dec_coef, float amp_rel_coef, float sus_level,
                                          float filt_att_coef, float filt_dec_coef, float filt_rel_coef, float f_sus_level) {
    // 1. Amplitude Lifecycle Tracking (exponential)
    switch (voice->env_state) {
        case ADSR_ATTACK:
            voice->env_level += (voice->amp_target - voice->env_level) * amp_att_coef;
            if (voice->env_level >= voice->amp_target - 0.001f) {
                voice->env_level = voice->amp_target;
                voice->env_state = ADSR_DECAY;
            }
            break;
        case ADSR_DECAY:
            voice->env_level += (sus_level - voice->env_level) * amp_dec_coef;
            if (fabsf(voice->env_level - sus_level) < 0.001f) {
                voice->env_level = sus_level;
                voice->env_state = ADSR_SUSTAIN;
            }
            break;
        case ADSR_SUSTAIN:
            voice->env_level = sus_level;
            break;
        case ADSR_RELEASE:
            voice->env_level += (0.0f - voice->env_level) * amp_rel_coef;
            if (voice->env_level <= 0.001f) {
                voice->env_level = 0.0f;
                voice->env_state = ADSR_IDLE;
                voice->filt_env_state = ADSR_IDLE;
            }
            break;
        default: break;
    }

    // 2. Filter Cutoff Modulation Envelope Tracking (exponential)
    switch (voice->filt_env_state) {
        case ADSR_ATTACK:
            voice->filt_env_level += (1.0f - voice->filt_env_level) * filt_att_coef;
            if (voice->filt_env_level >= 0.999f) {
                voice->filt_env_level = 1.0f;
                voice->filt_env_state = ADSR_DECAY;
            }
            break;
        case ADSR_DECAY:
            voice->filt_env_level += (f_sus_level - voice->filt_env_level) * filt_dec_coef;
            if (fabsf(voice->filt_env_level - f_sus_level) < 0.001f) {
                voice->filt_env_level = f_sus_level;
                voice->filt_env_state = ADSR_SUSTAIN;
            }
            break;
        case ADSR_SUSTAIN:
            voice->filt_env_level = f_sus_level;
            break;
        case ADSR_RELEASE:
            voice->filt_env_level += (0.0f - voice->filt_env_level) * filt_rel_coef;
            if (voice->filt_env_level <= 0.001f) {
                voice->filt_env_level = 0.0f;
            }
            break;
        default: break;
    }
}

/**
 * Module: Oscillator Core
 * Drives phase execution loops and returns structural mixed sound signals.
 */
// Simple LCG random for noise oscillator
static inline float noise_next(SynthVoice* voice) {
    voice->noise_seed = voice->noise_seed * 1664525u + 1013904223u;
    return (float)(voice->noise_seed & 0x7FFFFFFF) / 1073741824.0f - 1.0f;
}

static inline float voice_get_oscillators(SynthVoice* voice, const float* sine_table,
                                          int wave1_sel, float o1_lev,
                                          int wave2_sel, float o2_lev, int mix_md,
                                          float pulse_width) {
    /* Both oscillators always shared one phase; keep a single phase counter
     * and a precomputed increment (set at note-on / glide change). */
    voice->osc1_phase += voice->phase_inc;
    if (voice->osc1_phase >= 1.0) voice->osc1_phase -= 1.0;

    float sample_osc1;
    if (wave1_sel == 5) {
        sample_osc1 = noise_next(voice) * o1_lev;
    } else {
        sample_osc1 = render_waveform(wave1_sel, voice->osc1_phase, pulse_width,
                                      sine_table) * o1_lev;
    }

    float sample_osc2;
    if (wave2_sel == 5) {
        sample_osc2 = noise_next(voice) * o2_lev;
    } else {
        sample_osc2 = render_waveform(wave2_sel, voice->osc1_phase, pulse_width,
                                      sine_table) * o2_lev;
    }

    if (mix_md == 0)      return sample_osc1 + sample_osc2;
    if (mix_md == 1)      return sample_osc1 - sample_osc2;
    return sample_osc1 * sample_osc2 * 2.0f; 
}

/**
 * Module: Non-linear Filter Ladder
 * Computes 4-pole topology paths using soft-saturating feedback algorithms.
 */
static inline float voice_run_filter(SynthVoice* voice, float input, float dynamic_cutoff, float res_q) {
    float raw_feedback = input - (res_q * 4.0f * voice->filter_state[3]);
    float resonance_feedback = fast_tanh_audio(raw_feedback);

    voice->filter_state[0] += dynamic_cutoff * (resonance_feedback - voice->filter_state[0]);
    voice->filter_state[1] += dynamic_cutoff * (voice->filter_state[0] - voice->filter_state[1]);
    voice->filter_state[2] += dynamic_cutoff * (voice->filter_state[1] - voice->filter_state[2]);
    voice->filter_state[3] += dynamic_cutoff * (voice->filter_state[2] - voice->filter_state[3]);

    return voice->filter_state[3];
}

/* --- STANDARD SYSTEM LIFECYCLE CALLBACKS --- */

static LV2_Handle instantiate(const LV2_Descriptor* desc, double rate, const char* path, const LV2_Feature* const* features) {
    GrumpyPolysynth* self = (GrumpyPolysynth*)calloc(1, sizeof(GrumpyPolysynth));
    if (!self) return NULL;

    self->sample_rate = rate;
    self->lfo_phase   = 0.0;
    self->active_voice_count = 0;
    self->voice_counter = 0;
    self->last_note = -1;
    self->active_mask = 0;

    for (uint32_t i = 0; i < SINE_TABLE_SIZE; ++i) {
        self->sine_table[i] = (float)sin(2.0 * M_PI * (double)i /
                                        (double)SINE_TABLE_SIZE);
    }

    for (int i = 0; i < MAX_VOICES; i++) {
        self->voices[i].osc1_phase = 0.0;
        self->voices[i].phase_inc = 0.0;
        self->voices[i].env_state = ADSR_IDLE;
        self->voices[i].env_level = 0.0f;
        self->voices[i].filt_env_state = ADSR_IDLE;
        self->voices[i].filt_env_level = 0.0f;
        self->voices[i].voice_birth = 0;
        self->voices[i].glide_target_freq = 0.0;
        self->voices[i].glide_current_freq = 0.0;
        self->voices[i].glide_active = false;
        self->voices[i].noise_seed = 12345u + (uint32_t)i * 7919u;
        self->voices[i].vel_norm = 1.0f;
        self->voices[i].amp_target = 1.0f;
        for (int f = 0; f < 4; f++) self->voices[i].filter_state[f] = 0.0f;
    }

    for (int i = 0; features[i]; ++i) {
        if (!strcmp(features[i]->URI, LV2_URID__map)) {
            self->urid_map = (LV2_URID_Map*)features[i]->data;
            break;
        }
    }

    if (!self->urid_map) {
        free(self);
        return NULL;
    }

    self->uris.midi_Event = self->urid_map->map(self->urid_map->handle, LV2_MIDI__MidiEvent);
    return (LV2_Handle)self;
}

static void connect_port(LV2_Handle instance, uint32_t port, void* data) {
    GrumpyPolysynth* self = (GrumpyPolysynth*)instance;
    switch (port) {
        case 0:  self->midi_in       = (const LV2_Atom_Sequence*)data; break;
        case 1:  self->output        = (float*)data; break;
        case 2:  self->volume        = (const float*)data; break;
        case 3:  self->lfo_speed     = (const float*)data; break;
        case 4:  self->cutoff        = (const float*)data; break;
        case 5:  self->waveform      = (const float*)data; break;
        case 6:  self->lfo_amount    = (const float*)data; break;
        case 7:  self->waveform_osc2 = (const float*)data; break;
        case 8:  self->attack        = (const float*)data; break;
        case 9:  self->decay         = (const float*)data; break;
        case 10: self->sustain       = (const float*)data; break;
        case 11: self->release       = (const float*)data; break;
        case 12: self->osc1_level    = (const float*)data; break;
        case 13: self->osc2_level    = (const float*)data; break;
        case 14: self->mix_mode      = (const float*)data; break;
        case 15: self->resonance     = (const float*)data; break;
        case 16: self->f_attack      = (const float*)data; break;
        case 17: self->f_decay       = (const float*)data; break;
        case 18: self->f_sustain     = (const float*)data; break;
        case 19: self->f_env_amount  = (const float*)data; break;
        case 20: self->portamento_mode = (const float*)data; break;
        case 21: self->glide_time      = (const float*)data; break;
        case 22: self->pulse_width     = (const float*)data; break;
        case 23: self->vel_to_amp      = (const float*)data; break;
        case 24: self->vel_to_filter   = (const float*)data; break;
        case 25: self->unison_voices   = (const float*)data; break;
        case 26: self->unison_spread   = (const float*)data; break;
    }
}

static void run(LV2_Handle instance, uint32_t n_samples) {
    GrumpyPolysynth* self = (GrumpyPolysynth*)instance;
    if (!self->output) return;

    const float* sine_table = self->sine_table;

    // Capture global tracking buffers
    float vol = *self->volume;
    double lfo_incr = *self->lfo_speed / self->sample_rate;
    // Cutoff in Hz (musical range), converted to filter coefficient
    float cutoff_hz = *self->cutoff;
    if (cutoff_hz < 20.0f)  cutoff_hz = 20.0f;
    if (cutoff_hz > 20000.0f) cutoff_hz = 20000.0f;
    float base_cutoff = 1.0f - expf(-2.0f * (float)M_PI * cutoff_hz / (float)self->sample_rate);
    if (base_cutoff > 0.5f) base_cutoff = 0.5f;  // stability clamp for 4-pole ladder
    int wave1_sel = (int)(*self->waveform + 0.5f);
    int wave2_sel = (int)(*self->waveform_osc2 + 0.5f);
    float lfo_amt = *self->lfo_amount;
    int port_md = (int)(*self->portamento_mode + 0.5f);
    float glide_t = *self->glide_time;
    if (glide_t < 0.0f) glide_t = 0.0f;
    float v2a = *self->vel_to_amp;
    float v2f = *self->vel_to_filter;
    int   uni_n = (int)(*self->unison_voices + 0.5f);
    if (uni_n < 1) uni_n = 1;
    if (uni_n > 4) uni_n = 4;
    float uni_spread = *self->unison_spread;
    if (uni_spread < 0.0f) uni_spread = 0.0f;
    if (uni_spread > 1.0f) uni_spread = 1.0f;


    float o1_lev = *self->osc1_level;
    float o2_lev = *self->osc2_level;
    int mix_md = (int)(*self->mix_mode + 0.5f);
    float res_q = *self->resonance;
    
    // Enforce unipolar positive constraint for filter envelope depth
    float filt_env_amt = *self->f_env_amount;
    if (filt_env_amt < 0.0f) {
        filt_env_amt = 0.0f;
    }

    // Time calculations (parameters directly in seconds)
    float att_time  = *self->attack;
    float dec_time  = *self->decay;
    float sus_level = *self->sustain;
    float rel_time  = *self->release;

    float f_att_time = *self->f_attack;
    float f_dec_time = *self->f_decay;
    float f_sus_level = *self->f_sustain;

    // Boundary normalization steps
    if (att_time < 0.001f)  att_time = 0.001f;
    if (dec_time < 0.001f)  dec_time = 0.001f;
    if (rel_time < 0.001f)  rel_time = 0.001f;
    if (sus_level < 0.0f)   sus_level = 0.0f;
    if (sus_level > 1.0f)   sus_level = 1.0f;

    if (f_att_time < 0.001f) f_att_time = 0.001f;
    if (f_dec_time < 0.001f) f_dec_time = 0.001f;
    if (f_sus_level < 0.0f)  f_sus_level = 0.0f;
    if (f_sus_level > 1.0f)  f_sus_level = 1.0f;

    // Exponential ADSR coefficients: reaches ~99.75% of target in the specified time
    float amp_att_coef = 1.0f - expf(-6.0f / (att_time * self->sample_rate));
    float amp_dec_coef = 1.0f - expf(-6.0f / (dec_time * self->sample_rate));
    float amp_rel_coef = 1.0f - expf(-6.0f / (rel_time * self->sample_rate));

    float filt_att_coef = 1.0f - expf(-6.0f / (f_att_time * self->sample_rate));
    float filt_dec_coef = 1.0f - expf(-6.0f / (f_dec_time * self->sample_rate));
    float filt_rel_coef = 1.0f - expf(-6.0f / (rel_time * self->sample_rate));

    float poly_gain_scalar = vol / (float)MAX_VOICES;
    const LV2_Atom_Event* ev = lv2_atom_sequence_begin(&(self->midi_in)->body);

    for (uint32_t i = 0; i < n_samples; ++i) {
        
        while (!lv2_atom_sequence_is_end(&(self->midi_in)->body, self->midi_in->atom.size, ev)) {
            if (ev->time.frames > i) break;

            if (ev->body.type == self->uris.midi_Event) {
                const uint8_t* const msg = (const uint8_t*)(ev + 1);
                uint8_t status  = msg[0] & 0xF0;
                if (msg[0] > 0x7F) { 
                    uint8_t note_id = msg[1];
                    uint8_t vel     = msg[2];

                    if (status == 0x90 && vel > 0) { 
                        bool legato_retrigger = (port_md == 2 && self->last_note >= 0);
                        bool mono_mode      = (port_md == 1);

                        if (mono_mode || legato_retrigger) {
                            // Release all other voices (mono/legato)
                            uint32_t live = self->active_mask;
                            while (live) {
                                int v = voice_mask_first(live);
                                live &= live - 1;
                                if (self->voices[v].env_state != ADSR_IDLE) {
                                    self->voices[v].env_state = ADSR_RELEASE;
                                    self->voices[v].filt_env_state = ADSR_RELEASE;
                                }
                            }
                            self->active_voice_count = 0;
                        }

                        // Collect target voices: idle first, then steal oldest.
                        // Both searches walk bitmasks instead of all 16 slots.
                        int target_voices[4];
                        int num_found = 0;
                        uint32_t idle = (~self->active_mask) & ((1u << MAX_VOICES) - 1u);
                        while (idle && num_found < uni_n) {
                            int v = voice_mask_first(idle);
                            idle &= idle - 1;
                            target_voices[num_found++] = v;
                        }

                        int stolen_needed = uni_n - num_found;
                        for (int s = 0; s < stolen_needed && num_found < uni_n; s++) {
                            uint32_t oldest_birth = UINT32_MAX;
                            int target = -1;
                            uint32_t live = self->active_mask;
                            while (live) {
                                int v = voice_mask_first(live);
                                live &= live - 1;
                                if (self->voices[v].env_state != ADSR_IDLE &&
                                    self->voices[v].voice_birth < oldest_birth) {
                                    oldest_birth = self->voices[v].voice_birth;
                                    target = v;
                                }
                            }
                            if (target >= 0) {
                                target_voices[num_found++] = target;
                            }
                        }

                        // Only newly-allocated (idle) voices increase the count
                        self->active_voice_count += num_found;

                        double base_freq = 440.0 * pow(2.0, (note_id - 69) / 12.0);
                        float vel_norm = vel / 127.0f;
                        float amp_target = 1.0f - v2a + vel_norm * v2a;

                        for (int u = 0; u < num_found; u++) {
                            int v = target_voices[u];

                            // Detune: spread voices evenly around center
                            double detune = (u - (uni_n - 1) / 2.0) * uni_spread * 2.0; // semitones
                            double freq = base_freq * pow(2.0, detune / 12.0);

                            // Only the first unison voice handles glide
                            if (u == 0) {
                                if (glide_t > 0.001f && self->last_note >= 0 && (port_md != 0)) {
                                    self->voices[v].glide_target_freq = freq;
                                    self->voices[v].glide_current_freq = 440.0 * pow(2.0, (self->last_note - 69) / 12.0);
                                    self->voices[v].glide_active = true;
                                } else {
                                    self->voices[v].glide_active = false;
                                    self->voices[v].glide_current_freq = freq;
                                    self->voices[v].glide_target_freq = freq;
                                }
                            } else {
                                self->voices[v].glide_active = false;
                                self->voices[v].glide_current_freq = freq;
                                self->voices[v].glide_target_freq = freq;
                            }

                            self->voices[v].note_id = note_id;
                            self->voices[v].osc_freq = self->voices[v].glide_current_freq;
                            self->voices[v].phase_inc = self->voices[v].osc_freq /
                                                        self->sample_rate;
                            self->voices[v].osc1_phase = 0.0;
                            voice_mask_set(&self->active_mask, v);
                            self->voices[v].env_level = 0.0f;
                            self->voices[v].filt_env_level = 0.0f;
                            self->voices[v].env_state = ADSR_ATTACK;
                            self->voices[v].filt_env_state = ADSR_ATTACK;
                            self->voices[v].voice_birth = self->voice_counter++;
                            self->voices[v].noise_seed = 12345u + self->voice_counter * 7919u;
                            self->voices[v].vel_norm = vel_norm;
                            self->voices[v].amp_target = amp_target;

                            for(int f=0; f<4; f++) self->voices[v].filter_state[f] = 0.0f;
                        }

                        self->last_note = note_id;
                    } 
                    else if (status == 0x80 || (status == 0x90 && vel == 0)) {
                        uint32_t live = self->active_mask;
                        while (live) {
                            int v = voice_mask_first(live);
                            live &= live - 1;
                            if (self->voices[v].env_state != ADSR_IDLE &&
                                self->voices[v].note_id == note_id) {
                                self->voices[v].env_state = ADSR_RELEASE;
                                self->voices[v].filt_env_state = ADSR_RELEASE;
                            }
                        }
                    }
                }
            }
            ev = lv2_atom_sequence_next(ev);
        }

        // Advance LFO (same table as the oscillators)
        self->lfo_phase += lfo_incr;
        if (self->lfo_phase >= 1.0) self->lfo_phase -= 1.0;
        float lfo_val = sine_from_phase(sine_table, self->lfo_phase) * 0.5f;

        float output_accumulator = 0.0f;

        // Process only live voices via the active bitmask
        uint32_t live = self->active_mask;
        while (live) {
            int v = voice_mask_first(live);
            live &= live - 1;
            if (self->voices[v].env_state == ADSR_IDLE) continue;

            // Execute Envelope Modules
            voice_update_envelopes(&self->voices[v], 
                                   amp_att_coef, amp_dec_coef, amp_rel_coef, sus_level,
                                   filt_att_coef, filt_dec_coef, filt_rel_coef, f_sus_level);

            // Post-envelope life check to accurately free audio block assignments
            if (self->voices[v].env_state == ADSR_IDLE) {
                voice_mask_clear(&self->active_mask, v);
                self->active_voice_count--;
                if (self->active_voice_count < 0) self->active_voice_count = 0;
                continue;
            }

            // Exponential filter curvature mapping
            float target_filt_env = self->voices[v].filt_env_level;
            float snappy_filt_env = target_filt_env * target_filt_env * target_filt_env;

            // Portamento / glide: smooth frequency toward target
            if (self->voices[v].glide_active && glide_t > 0.001f) {
                double glide_step = 1.0 / (glide_t * self->sample_rate);
                if (glide_step > 1.0) glide_step = 1.0;
                double diff = self->voices[v].glide_target_freq - self->voices[v].glide_current_freq;
                self->voices[v].glide_current_freq += diff * glide_step;
                if (fabs(diff) < 0.5) {
                    self->voices[v].glide_current_freq = self->voices[v].glide_target_freq;
                    self->voices[v].glide_active = false;
                }
                self->voices[v].osc_freq = self->voices[v].glide_current_freq;
                self->voices[v].phase_inc = self->voices[v].osc_freq /
                                            self->sample_rate;
            }

            // Execute Oscillator Generator Module
            float mixed_osc = voice_get_oscillators(&self->voices[v], sine_table,
                                                    wave1_sel, o1_lev,
                                                    wave2_sel, o2_lev, mix_md,
                                                    *self->pulse_width);

            // Apply Envelope Volume VCA Step
            float voice_audio_signal = mixed_osc * self->voices[v].env_level;

            // Generate Additive Cutoff Targets
            float vel_filt = 1.0f - v2f + self->voices[v].vel_norm * v2f;
            float dynamic_cutoff = base_cutoff + 
                                   (lfo_val * lfo_amt * 0.15f) + 
                                   (snappy_filt_env * filt_env_amt * vel_filt * 0.5f);

            if (dynamic_cutoff < 0.005f) dynamic_cutoff = 0.005f;
            if (dynamic_cutoff > 0.550f) dynamic_cutoff = 0.550f;

            // Execute Filter Processor Module
            output_accumulator += voice_run_filter(&self->voices[v], voice_audio_signal, dynamic_cutoff, res_q);
        }

        self->output[i] = output_accumulator * poly_gain_scalar;
    }
}

static void cleanup(LV2_Handle instance) {
    free(instance);
}

static const LV2_Descriptor descriptor = {
    .URI = "https://grumpydog.dev/plugins/polysynth",
    .instantiate = instantiate,
    .connect_port = connect_port,
    .activate = NULL,
    .run = run,
    .deactivate = NULL,
    .cleanup = cleanup,
    .extension_data = NULL
};

LV2_SYMBOL_EXPORT const LV2_Descriptor* lv2_descriptor(uint32_t index) {
    return (index == 0) ? &descriptor : NULL;
}
