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

    // Volume Envelope State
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

/* --- DECOUPLED MODULES --- */

/**
 * Module: Waveform Renderer
 */
static inline float render_waveform(int selection, double phase) {
    switch (selection) {
        case 1: return sin(phase * 2.0 * M_PI);
        case 2: return (phase < 0.5) ? 1.0f : -1.0f;
        case 3: return (phase * 2.0) - 1.0;
        default: return 0.0f;
    }
}

/**
 * Module: Envelope Engine
 * Advances tracking internal state machines for a single polyphonic voice.
 */
static inline void voice_update_envelopes(SynthVoice* voice, 
                                          float amp_att_inc, float amp_dec_inc, float amp_rel_inc, float sus_level,
                                          float filt_att_inc, float filt_dec_inc, float filt_rel_inc, float f_sus_level) {
    // 1. Amplitude Lifecycle Tracking
    switch (voice->env_state) {
        case ADSR_ATTACK:
            voice->env_level += amp_att_inc;
            if (voice->env_level >= 1.0f) {
                voice->env_level = 1.0f;
                voice->env_state = ADSR_DECAY;
            }
            break;
        case ADSR_DECAY:
            if (voice->env_level > sus_level) {
                voice->env_level -= amp_dec_inc;
                if (voice->env_level <= sus_level) {
                    voice->env_level = sus_level;
                    voice->env_state = ADSR_SUSTAIN;
                }
            } else {
                voice->env_level = sus_level;
                voice->env_state = ADSR_SUSTAIN;
            }
            break;
        case ADSR_SUSTAIN:
            voice->env_level = sus_level;
            break;
        case ADSR_RELEASE:
            voice->env_level -= amp_rel_inc;
            if (voice->env_level <= 0.0f) {
                voice->env_level = 0.0f;
                voice->env_state = ADSR_IDLE;
                voice->filt_env_state = ADSR_IDLE;
            }
            break;
        default: break;
    }

    // 2. Filter Cutoff Modulation Envelope Tracking
    switch (voice->filt_env_state) {
        case ADSR_ATTACK:
            voice->filt_env_level += filt_att_inc;
            if (voice->filt_env_level >= 1.0f) {
                voice->filt_env_level = 1.0f;
                voice->filt_env_state = ADSR_DECAY;
            }
            break;
        case ADSR_DECAY:
            if (voice->filt_env_level > f_sus_level) {
                voice->filt_env_level -= filt_dec_inc;
                if (voice->filt_env_level <= f_sus_level) {
                    voice->filt_env_level = f_sus_level;
                    voice->filt_env_state = ADSR_SUSTAIN;
                }
            } else {
                voice->filt_env_level = f_sus_level;
                voice->filt_env_state = ADSR_SUSTAIN;
            }
            break;
        case ADSR_SUSTAIN:
            voice->filt_env_level = f_sus_level;
            break;
        case ADSR_RELEASE:
            voice->filt_env_level -= filt_rel_inc;
            if (voice->filt_env_level <= 0.0f) {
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
static inline float voice_get_oscillators(SynthVoice* voice, double sample_rate, 
                                          int wave1_sel, float o1_lev, 
                                          int wave2_sel, float o2_lev, int mix_md) {
    double phase_incr = voice->osc_freq / sample_rate;
    
    voice->osc1_phase += phase_incr;
    if (voice->osc1_phase >= 1.0) voice->osc1_phase -= 1.0;
    
    voice->osc2_phase += phase_incr;
    if (voice->osc2_phase >= 1.0) voice->osc2_phase -= 1.0;

    float sample_osc1 = render_waveform(wave1_sel, voice->osc1_phase) * o1_lev;
    float sample_osc2 = render_waveform(wave2_sel, voice->osc2_phase) * o2_lev;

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
    float resonance_feedback = tanhf(raw_feedback);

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

static void run(LV2_Handle instance, uint32_t n_samples) {
    GrumpyPolysynth* self = (GrumpyPolysynth*)instance;
    if (!self->output) return;

    // Capture global tracking buffers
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
    
    // Enforce unipolar positive constraint for filter envelope depth
    float filt_env_amt = *self->f_env_amount;
    if (filt_env_amt < 0.0f) {
        filt_env_amt = 0.0f;
    }

    // Time calculations
    float att_time  = *self->attack * 0.5f;       
    float dec_time  = *self->decay * 2.0f;        
    float sus_level = *self->sustain;             
    float rel_time  = *self->release * 0.5f;      

    float f_att_time = *self->f_attack * 0.5f;
    float f_dec_time = *self->f_decay * 2.0f;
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

    float amp_att_inc = 1.0f / (att_time * self->sample_rate);
    float amp_dec_inc = (1.0f - sus_level) / (dec_time * self->sample_rate);
    float amp_rel_inc = (sus_level > 0.001f) ? (sus_level / (rel_time * self->sample_rate)) : (1.0f / (rel_time * self->sample_rate));

    float filt_att_inc = 1.0f / (f_att_time * self->sample_rate);
    float filt_dec_inc = (1.0f - f_sus_level) / (f_dec_time * self->sample_rate);
    float filt_rel_inc = (f_sus_level > 0.001f) ? (f_sus_level / (rel_time * self->sample_rate)) : (1.0f / (rel_time * self->sample_rate));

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
                        if (self->active_voice_count == 0) self->lfo_phase = 0.0;

                        int target_voice = -1;
                        for (int v = 0; v < MAX_VOICES; v++) {
                            if (self->voices[v].env_state == ADSR_IDLE) {
                                target_voice = v;
                                break;
                            }
                        }
                        
                        if (target_voice == -1) target_voice = 0; 
                        else self->active_voice_count++;

                        self->voices[target_voice].note_id = note_id;
                        self->voices[target_voice].osc_freq = 440.0 * pow(2.0, (note_id - 69) / 12.0);
                        self->voices[target_voice].osc1_phase = 0.0;
                        self->voices[target_voice].osc2_phase = 0.0;
                        self->voices[target_voice].env_level = 0.0f;
                        self->voices[target_voice].filt_env_level = 0.0f;
                        self->voices[target_voice].env_state = ADSR_ATTACK;
                        self->voices[target_voice].filt_env_state = ADSR_ATTACK;
                        
                        for(int f=0; f<4; f++) self->voices[target_voice].filter_state[f] = 0.0f;
                    } 
                    else if (status == 0x80 || (status == 0x90 && vel == 0)) { 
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

        // Advance LFO
        self->lfo_phase += lfo_incr;
        if (self->lfo_phase >= 1.0) self->lfo_phase -= 1.0;
        float lfo_val = sin(self->lfo_phase * 2.0 * M_PI) * 0.5f; 

        float output_accumulator = 0.0f;

        // Process Synthesizer Voices
        for (int v = 0; v < MAX_VOICES; v++) {
            if (self->voices[v].env_state == ADSR_IDLE) continue;

            // Execute Envelope Modules
            voice_update_envelopes(&self->voices[v], 
                                   amp_att_inc, amp_dec_inc, amp_rel_inc, sus_level,
                                   filt_att_inc, filt_dec_inc, filt_rel_inc, f_sus_level);

            // Post-envelope life check to accurately free audio block assignments
            if (self->voices[v].env_state == ADSR_IDLE) {
                self->active_voice_count--;
                if (self->active_voice_count < 0) self->active_voice_count = 0;
                continue;
            }

            // Exponential filter curvature mapping
            float target_filt_env = self->voices[v].filt_env_level;
            float snappy_filt_env = target_filt_env * target_filt_env * target_filt_env;

            // Execute Oscillator Generator Module
            float mixed_osc = voice_get_oscillators(&self->voices[v], self->sample_rate,
                                                    wave1_sel, o1_lev, 
                                                    wave2_sel, o2_lev, mix_md);

            // Apply Envelope Volume VCA Step
            float voice_audio_signal = mixed_osc * self->voices[v].env_level;

            // Generate Additive Cutoff Targets
            float dynamic_cutoff = base_cutoff + 
                                   (lfo_val * lfo_amt * 0.15f) + 
                                   (snappy_filt_env * filt_env_amt * 0.5f);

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
