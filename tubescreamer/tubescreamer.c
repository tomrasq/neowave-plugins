#include <lv2/core/lv2.h>
#include <math.h>
#include <stdlib.h>

#define ANTI_DENORMAL 1e-15f

// Physical Constants for 1N4148 Silicon Diodes (Real TS Diodes)
#define IS 2.5e-9f   // Saturation current for 1N4148
#define N_VT 0.049f  // Emission coefficient (n ~ 1.9) * Thermal Voltage (25.85mV)

typedef struct {
    float* input;
    float* output;
    float* drive;  // Port index 2 (1.0 to 100.0)
    float* volume; // Port index 3 (0.0 to 2.0)
    float* tone;   // Port index 4 (0.0 to 1.0)
    
    // State variables
    float hp_state;
    float lp_state;
    float clip_lp_state;
    float prev_vd; 
    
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
    
    float drive_knob = *self->drive;
    float volume_knob = *self->volume;
    float tone_knob = *self->tone;

    // --- Component-Accurate Potentiometer Taper ---
    // Maps 1-100 to a standard Audio (Logarithmic) taper curve for the 500k pot.
    // This naturally compresses the low end (1-20) for smoother tube saturation.
    float pot_normalized = (drive_knob - 1.0f) / 99.0f;
    float R_pot = 500000.0f * powf(pot_normalized, 2.0f); // Log curve approximation
    
    // The real circuit has a 51k resistor in series with the 500k pot
    float R_drive = 51000.0f + R_pot; 
    
    float dt = 1.0f / self->sample_rate;
    
    // 4.7k resistor + 0.047uF capacitor (~720Hz High Pass)
    float hp_alpha = dt / ((4700.0f * 0.000000047f) + dt);
    
    // Tone Stack Approximation (Passive equivalent of the active pan)
    float tone_cutoff = 400.0f + (tone_knob * 3000.0f);
    float lp_alpha = dt / ((1.0f / (2.0f * M_PI * tone_cutoff)) + dt);

    // 51pF Capacitor in the feedback loop (Tames harsh highs and prevents solver failure)
    float clipping_lp_freq = 1.0f / (2.0f * M_PI * R_drive * 51e-12f);
    if (clipping_lp_freq > 20000.0f) clipping_lp_freq = 20000.0f;
    float clip_lp_alpha = dt / ((1.0f / (2.0f * M_PI * clipping_lp_freq)) + dt);

    if (isnan(self->prev_vd) || isinf(self->prev_vd)) self->prev_vd = 0.0f;

    for (uint32_t i = 0; i < n_samples; ++i) {
        float v_in = self->input[i] + ANTI_DENORMAL;

        // 1. High-Pass Filter (The classic TS "Mid-Hump" shaping)
        self->hp_state += hp_alpha * (v_in - self->hp_state);
        
        // Voltage across the 4.7k resistor
        float v_opamp_in = v_in - self->hp_state; 

        // 2. Hardware-Accurate Newton-Raphson Solver
        float v_target = v_opamp_in * (R_drive / 4700.0f); 
        float v_d = self->prev_vd; 
        
        for(int j = 0; j < 6; j++) { 
            float sinh_vd = sinhf(v_d / N_VT);
            float cosh_vd = coshf(v_d / N_VT);
            
            // Equation: Vd + (R_drive * Diode Current) - Target OpAmp Voltage = 0
            float f = v_d + R_drive * 2.0f * IS * sinh_vd - v_target;
            float df = 1.0f + R_drive * (2.0f * IS / N_VT) * cosh_vd;
            
            float step = f / df;
            v_d = v_d - step;
            
            // Clamp strictly to realistic forward voltage limits of 1N4148 diodes
            if (v_d > 0.85f) v_d = 0.85f;
            if (v_d < -0.85f) v_d = -0.85f;
        }
        self->prev_vd = v_d;

        // Apply the 51pF feedback capacitor smoothing directly to the diode voltage
        self->clip_lp_state += clip_lp_alpha * (v_d - self->clip_lp_state);

        // 3. True Non-Inverting Op-Amp Output (Vin + V_feedback)
        float v_clipping_stage_out = v_opamp_in + self->clip_lp_state;

        // 4. Tone Stack (Low Pass)
        self->lp_state += lp_alpha * (v_clipping_stage_out - self->lp_state);
        
        // 5. Output Stage (0.5x scaling approximates typical unity gain at center volume)
        self->output[i] = self->lp_state * volume_knob * 0.5f;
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
