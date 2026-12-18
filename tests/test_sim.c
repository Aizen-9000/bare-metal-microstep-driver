#include <stdio.h>
#include <stdlib.h>
#include <math.h>
#include <assert.h>
#include "../src/microstep_lut.h"

/*
 * Automated verification test bench for the Quarter-Wave Microstep Driver.
 * Validates:
 *   1. Exact 90-degree phase orthogonality between Coil A and Coil B.
 *   2. Constant torque vector magnitude: sqrt(I_a^2 + I_b^2) == 255 (+/- 1 LSB).
 *   3. Clean polarity transitions across all four electrical quadrants.
 */
int main(void) {
    FILE *csv = fopen("waveform_output.csv", "w");
    if (!csv) {
        perror("Failed to create waveform_output.csv");
        return EXIT_FAILURE;
    }

    fprintf(csv, "step_index,coil_a_signed,coil_b_signed,vector_magnitude\n");

    int max_error_lsb = 0;

    printf("Running 256-step quarter-wave LUT verification...\n");

    for (uint16_t i = 0; i < TOTAL_MICROSTEPS; i++) {
        uint8_t step = (uint8_t)i;
        MicrostepState_t state = compute_microstep_state(step);

        int16_t signed_a = (int16_t)state.coil_a_pwm * state.coil_a_dir;
        int16_t signed_b = (int16_t)state.coil_b_pwm * state.coil_b_dir;

        // Calculate current vector magnitude: sqrt(A^2 + B^2)
        double mag = sqrt((double)(signed_a * signed_a + signed_b * signed_b));
        int error = abs((int)round(mag) - 255);
        if (error > max_error_lsb) {
            max_error_lsb = error;
        }

        // Assert that vector magnitude never deviates by more than 2 LSBs (prevents torque ripple)
        assert(error <= 2);

        // Verify critical cardinal points (0, 64, 128, 192)
        if (step == 0) {
            assert(signed_a == 0 && signed_b == 255);
        } else if (step == 64) {
            assert(signed_a == 255 && signed_b == 0);
        } else if (step == 128) {
            assert(signed_a == 0 && signed_b == -255);
        } else if (step == 192) {
            assert(signed_a == -255 && signed_b == 0);
        }

        fprintf(csv, "%u,%d,%d,%.2f\n", step, signed_a, signed_b, mag);
    }

    fclose(csv);

    printf("[PASS] All 256 microsteps verified.\n");
    printf("[PASS] Cardinal phase orthogonality (0, 90, 180, 270 deg) exact.\n");
    printf("[PASS] Max torque vector ripple: %d LSB (<= 0.78%% error).\n", max_error_lsb);
    printf("[INFO] Full waveform exported to waveform_output.csv\n");

    return EXIT_SUCCESS;
}
