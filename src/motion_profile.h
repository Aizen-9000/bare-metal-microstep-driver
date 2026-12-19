#ifndef MOTION_PROFILE_H
#define MOTION_PROFILE_H

#include <stdint.h>
#include <stdbool.h>

// Q16.16 Fixed-Point Scaling Factor (1.0 == 65536)
#define FP_SHIFT 16
#define FP_ONE   (1 << FP_SHIFT)

/*
 * Trapezoidal Velocity Profile State (Pure Integer Q16.16)
 */
typedef struct {
    int32_t current_pos;      // Current step position
    int32_t target_pos;       // Desired target step position
    int32_t current_vel_fp;   // Current velocity (steps/sec in Q16.16)
    int32_t max_vel_fp;       // Cruise velocity limit (steps/sec in Q16.16)
    int32_t accel_fp;         // Acceleration rate (steps/sec^2 in Q16.16)
    uint32_t dt_us;           // Control loop tick period in microseconds
    bool    is_moving;
} TrapezoidPlanner_t;

/*
 * Discrete Fixed-Point PID Controller (Q16.16)
 */
typedef struct {
    int32_t kp_fp;            // Proportional gain (Q16.16)
    int32_t ki_fp;            // Integral gain (Q16.16)
    int32_t kd_fp;            // Derivative gain (Q16.16)
    int32_t integral_fp;      // Accumulated integral term
    int32_t integral_limit;   // Anti-windup clamp
    int32_t prev_error;       // Last error sample
    int32_t output_limit;     // Max control output clamp
} FixedPID_t;

void planner_init(TrapezoidPlanner_t *p, int32_t max_vel, int32_t accel, uint32_t dt_us);
void planner_set_target(TrapezoidPlanner_t *p, int32_t target_steps);
int32_t planner_update(TrapezoidPlanner_t *p);

void pid_init(FixedPID_t *pid, int32_t kp_fp, int32_t ki_fp, int32_t kd_fp, int32_t out_limit);
int32_t pid_compute(FixedPID_t *pid, int32_t setpoint, int32_t measured);

#endif // MOTION_PROFILE_H
