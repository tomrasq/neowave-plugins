#include <lv2/core/lv2.h>
#include <math.h>
#include <stdlib.h>

#define ANTI_DENORMAL 1e-15f

// Physical Constants for 1N4148 Diodes
#define IS 1e-9f   // Saturation current 
#define VT 0.026f  // Thermal voltage at room temperature

typedef struct {
    float* input;
    float* output;
    float* drive;  // Port index 2 (1.0 to 100.0)
    float* volume; // Port index 3 (0.0 to 2.0)
    float* tone;   // Port index 4 (0.0 to 1.0)
    
    // State variables for filters and solver memory
    float hp_state;
    float lp_state;
    float prev_vd; // Memory of diode voltage for the solver's initial guess
    
    double sample_rate;
} TubeScreamerVA;

static LV2_Handle instantiate(const LV2_Descriptor* desc, double rate, const char* path, const LV2_Feature* const* features) {
    TubeScreamerVA* self = (TubeScreamerVA*)calloc(1, sizeof(TubeScreamerVA));
    self->sample_rate = rate;
    self->prev_vd = 0.0f;
    return (LV2_Handle)self;
}

static void connect_port(LV2_Handle instance, uint32_t port, void* data) {
    TubeScreamerVA* self = (TubeScreamerVA*)instance;
    switch (port) {
        case 0: self->input  = (float*)data; break;
        case 1: self->output = (float*)data; break;
        case 2: self->drive  = (float*)data; break;
        case 3: self->volume = (float*)data; break;
        case 4: self->tone   = (float*)data; break;
    }
}

static void run(LV2_Handle instance, uint32_t n_samples) {
    TubeScreamerVA* self = (TubeScreamerVA*)instance;
    
    // Normalize drive knob (assuming your TTL is 1.0 to 100.0)
    float drive_knob = *self->drive;
    float normalized_drive = (drive_knob - 1.0f) / 99.0f; 
    
    float volume_knob = *self->volume;
    float tone_knob = *self->tone;

    // --- THE CUSTOM TAPER (The 30% Magic Curve) ---
    float drive_taper;
    if (normalized_drive <= 0.30f) {
        // 0% to 30% on the GUI maps to 0% to 15% of the real circuit
        // This gives you that long, highly controllable clean/edge-of-breakup zone
        drive_taper = (normalized_drive / 0.30f) * 0.15f; 
    } else {
        // 30% to 100% on the GUI ramps exponentially to max resistance
        float x = (normalized_drive - 0.30f) / 0.70f; // Remap rest of knob to 0.0-1.0
        drive_taper = 0.15f + (0.85f * powf(x, 2.0f)); // Squared exponential ramp
    }

    // Apply the custom taper to the schematic's 500k pot
    float R_drive = 51000.0f + (drive_taper * 500000.0f);
    
    // Filter coefficients (Same as before)
    float dt = 1.0f / self->sample_rate;
    float hp_alpha = dt / ((4700.0f * 0.000000047f) + dt);
    float tone_cutoff = 400.0f + (tone_knob * 2600.0f);
    float lp_alpha = dt / ((1.0f / (2.0f * M_PI * tone_cutoff)) + dt);

    // --- THE HOT MOD (Internal Gain Staging) ---
    // Multiply input to simulate hot guitar pickups slamming the physical pedal
    float internal_trim = 4.0f; 

    for (uint32_t i = 0; i < n_samples; ++i) {
        // Boost the raw digital audio to "analog" levels
        float v_in = (self->input[i] * internal_trim) + ANTI_DENORMAL;

        // 1. High-Pass (Mid-Hump)
        self->hp_state += hp_alpha * (v_in - self->hp_state);
        float v_opamp_in = v_in - self->hp_state; 

        // 2. Newton-Raphson Solver for the Diodes
        float v_target = v_opamp_in * (R_drive / 4700.0f); 
        float v_d = self->prev_vd; 
        
        for(int j = 0; j < 3; j++) {
            float sinh_vd = sinhf(v_d / VT);
            float cosh_vd = coshf(v_d / VT);
            float f = v_d + R_drive * 2.0f * IS * sinh_vd - v_target;
            float df = 1.0f + R_drive * (2.0f * IS / VT) * cosh_vd;
            v_d = v_d - (f / df);
        }
        self->prev_vd = v_d;

        // 3. Op-Amp Output
        float v_clipping_stage_out = v_opamp_in + v_d;

        // 4. Tone Stack (Low Pass)
        self->lp_state += lp_alpha * (v_clipping_stage_out - self->lp_state);
        
        // 5. Output Stage
        // We divide by internal_trim so the volume doesn't blow out your DAW,
        // preserving the heavy saturation without changing the volume floor.
        self->output[i] = (self->lp_state / internal_trim) * volume_knob;
    }
}

static void cleanup(LV2_Handle instance) {
    free(instance);
}

static const LV2_Descriptor descriptor = {
    .URI = "https://grumpydog.dev/plugins/tubescreamer",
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
