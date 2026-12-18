#include "microstep_lut.h"

/*
 * Reconstructs full 0-255 sine magnitude and polarity from the 65-byte quarter-wave table.
 */
static inline void eval_wave(uint8_t phase_idx, uint8_t *pwm_out, int8_t *dir_out) {
    uint8_t quadrant = phase_idx >> 6;        // Divide by 64 (0, 1, 2, or 3)
    uint8_t offset   = phase_idx & 0x3F;      // Modulo 64 (0 to 63)

    switch (quadrant) {
        case 0: // 0 to 90 deg: Rising positive
            *pwm_out = SINE_QUARTER_LUT[offset];
            *dir_out = 1;
            break;
        case 1: // 90 to 180 deg: Falling positive
            *pwm_out = SINE_QUARTER_LUT[MICROSTEPS_PER_QUARTER - offset];
            *dir_out = 1;
            break;
        case 2: // 180 to 270 deg: Rising negative
            *pwm_out = SINE_QUARTER_LUT[offset];
            *dir_out = -1;
            break;
        case 3: // 270 to 360 deg: Falling negative
            *pwm_out = SINE_QUARTER_LUT[MICROSTEPS_PER_QUARTER - offset];
            *dir_out = -1;
            break;
    }
}

/*
 * Computes orthogonal Coil A (sin) and Coil B (cos = sin + 90 deg) PWM & H-Bridge polarities.
 */
MicrostepState_t compute_microstep_state(uint8_t step_index) {
    MicrostepState_t state;

    // Coil A follows sin(theta)
    eval_wave(step_index, &state.coil_a_pwm, &state.coil_a_dir);

    // Coil B follows cos(theta), which is sin(theta + 64 steps) in a 256-step cycle
    uint8_t cos_index = (uint8_t)(step_index + MICROSTEPS_PER_QUARTER);
    eval_wave(cos_index, &state.coil_b_pwm, &state.coil_b_dir);

    return state;
}
