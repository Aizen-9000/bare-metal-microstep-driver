#include <stdint.h>
#include "microstep_lut.h"

/*
 * Direct Memory-Mapped Hardware Registers for RP2040 (ARM Cortex-M0+)
 * Zero external SDK dependencies: talks directly to SIO, PWM, and TIMER blocks.
 */
#define SIO_BASE          0xD0000000U
#define SIO_GPIO_OUT_SET  (*(volatile uint32_t *)(SIO_BASE + 0x014U))
#define SIO_GPIO_OUT_CLR  (*(volatile uint32_t *)(SIO_BASE + 0x018U))

#define PWM_BASE          0x40050000U
#define PWM_CH0_CC        (*(volatile uint32_t *)(PWM_BASE + 0x00CU)) // Coil A Duty
#define PWM_CH1_CC        (*(volatile uint32_t *)(PWM_BASE + 0x020U)) // Coil B Duty

#define TIMER_BASE        0x40054000U
#define TIMER_TIMELR      (*(volatile uint32_t *)(TIMER_BASE + 0x00CU))
#define TIMER_ALARM0      (*(volatile uint32_t *)(TIMER_BASE + 0x010U))
#define TIMER_INTR        (*(volatile uint32_t *)(TIMER_BASE + 0x034U))

// GPIO Pin Assignments for Dual H-Bridge Control
#define PIN_COIL_A_DIR    2U
#define PIN_COIL_B_DIR    3U

static volatile uint8_t current_microstep = 0;
static volatile uint32_t step_interval_us = 250; // 4 kHz microstep rate

/*
 * Hardware Timer Alarm 0 Interrupt Service Routine (ISR)
 * Executes deterministically in O(1) time without floating-point math.
 */
void isr_timer_alarm_0(void) {
    // 1. Clear Timer Alarm 0 interrupt flag
    TIMER_INTR = (1U << 0);

    // 2. Schedule next deterministic interrupt
    TIMER_ALARM0 = TIMER_TIMELR + step_interval_us;

    // 3. Compute orthogonal PWM duty cycles and H-bridge polarities
    MicrostepState_t state = compute_microstep_state(current_microstep++);

    // 4. Write polarities directly to Single-Cycle IO (SIO) registers
    if (state.coil_a_dir > 0) SIO_GPIO_OUT_SET = (1U << PIN_COIL_A_DIR);
    else                      SIO_GPIO_OUT_CLR = (1U << PIN_COIL_A_DIR);

    if (state.coil_b_dir > 0) SIO_GPIO_OUT_SET = (1U << PIN_COIL_B_DIR);
    else                      SIO_GPIO_OUT_CLR = (1U << PIN_COIL_B_DIR);

    // 5. Update 8-bit hardware PWM compare registers
    PWM_CH0_CC = (uint32_t)state.coil_a_pwm;
    PWM_CH1_CC = (uint32_t)state.coil_b_pwm;
}
