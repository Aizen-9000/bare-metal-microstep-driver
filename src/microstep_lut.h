#ifndef MICROSTEP_LUT_H
#define MICROSTEP_LUT_H

#include <stdint.h>

#define MICROSTEPS_PER_QUARTER 64
#define TOTAL_MICROSTEPS (MICROSTEPS_PER_QUARTER * 4) // 256 microsteps per full cycle

/*
 * Pre-computed Quarter-Wave Sine Lookup Table: round(255 * sin((i / 64) * (pi / 2)))
 * Stored in 'const' so the linker places it in Flash/ROM rather than wasting SRAM.
 */
static const uint8_t SINE_QUARTER_LUT[MICROSTEPS_PER_QUARTER + 1] = {
      0,   6,  13,  19,  25,  31,  37,  44,
     50,  56,  62,  68,  74,  80,  86,  92,
     98, 103, 109, 115, 120, 126, 131, 136,
    142, 147, 152, 157, 162, 167, 171, 176,
    180, 185, 189, 193, 197, 201, 205, 208,
    212, 215, 219, 222, 225, 228, 231, 233,
    236, 238, 240, 242, 244, 246, 247, 249,
    250, 251, 252, 253, 254, 254, 255, 255,
    255
};

typedef struct {
    uint8_t coil_a_pwm;
    uint8_t coil_b_pwm;
    int8_t  coil_a_dir; // +1 or -1
    int8_t  coil_b_dir; // +1 or -1
} MicrostepState_t;

MicrostepState_t compute_microstep_state(uint8_t step_index);

#endif // MICROSTEP_LUT_H