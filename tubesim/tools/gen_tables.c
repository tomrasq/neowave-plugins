#include <stdio.h>
#include <math.h>

#define TABLE_SIZE 1024

// Koren Parameters for 12AT7
#define AT7_MU 60.0f
#define AT7_KG1 1450.0f
#define AT7_KP 400.0f
#define AT7_X 1.35f

// Koren Parameters for EL84
#define EL84_MU 19.0f
#define EL84_KG1 580.0f
#define EL84_KP 80.0f
#define EL84_KVB 25.0f
#define EL84_X 1.35f

// Simplified plate/grid voltages for signal mapping
#define V_PLATE 250.0f
#define V_GRID_MAX 2.0f

float calc_koren(float vin, float mu, float kg1, float kp, float x, float kvb) {
    // Map -1.0..1.0 input to grid voltage swings
    float vgk = vin * V_GRID_MAX;

    // Core Koren formula
    float e1 = (V_PLATE / kp) * logf(1.0f + expf(kp * (1.0f / mu + vgk / V_PLATE)));
    float ip = (e1 > 0) ? powf(e1, x) / kg1 : 0.0f;

    // Apply pentode "knee" if kvb > 0 (for EL84)
    if (kvb > 0.0f) {
        ip *= atanf(V_PLATE / kvb);
    }

    return ip;
}

int main() {
    printf("/* Generated Table - Physical Tube Models */\n");
    printf("#ifndef TABLES_H\n#define TABLES_H\n\n");
    printf("#define TABLE_SIZE %d\n\n", TABLE_SIZE);

    // Generate 12AT7 Table
    printf("static const float table_12at7[TABLE_SIZE] = {\n");
    float bias_at7 = calc_koren(0.0f, AT7_MU, AT7_KG1, AT7_KP, AT7_X, 0.0f);

    for (int i = 0; i < TABLE_SIZE; i++) {
        float x = (i / (float)(TABLE_SIZE - 1)) * 2.0f - 1.0f;
        float raw = calc_koren(x, AT7_MU, AT7_KG1, AT7_KP, AT7_X, 0.0f);

        // Normalize: Subtract bias and scale (approx 50x for 12AT7 levels)
        float out = (raw - bias_at7) * 30.0f;
        printf("    %ff%s\n", out, (i == TABLE_SIZE - 1) ? "" : ",");
    }
    printf("};\n\n");

    // Generate EL84 Table
    printf("static const float table_el84[TABLE_SIZE] = {\n");
    float bias_el84 = calc_koren(0.0f, EL84_MU, EL84_KG1, EL84_KP, EL84_X, EL84_KVB);

    for (int i = 0; i < TABLE_SIZE; i++) {
        float x = (i / (float)(TABLE_SIZE - 1)) * 2.0f - 1.0f;
        float raw = calc_koren(x, EL84_MU, EL84_KG1, EL84_KP, EL84_X, EL84_KVB);

        // Normalize: Subtract bias and scale (approx 20x for EL84 levels)
        float out = (raw - bias_el84) * 30.0f;
        printf("    %ff%s\n", out, (i == TABLE_SIZE - 1) ? "" : ",");
    }
    printf("};\n\n#endif\n");

    return 0;
}

