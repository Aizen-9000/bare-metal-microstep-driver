#include "motion_profile.h"
#include <stdlib.h>

void planner_init(TrapezoidPlanner_t *p, int32_t max_vel, int32_t accel, uint32_t dt_us) {
    p->current_pos    = 0;
    p->target_pos     = 0;
    p->current_vel_fp = 0;
    p->max_vel_fp     = max_vel << FP_SHIFT;
    p->accel_fp       = accel << FP_SHIFT;
    p->dt_us          = dt_us;
    p->is_moving      = false;
}

void planner_set_target(TrapezoidPlanner_t *p, int32_t target_steps) {
    p->target_pos = target_steps;
    p->is_moving  = (p->current_pos != p->target_pos);
}

/*
 * Updates velocity and steps every dt_us using a deterministic trapezoidal profile.
 * Returns the updated integer step position.
 */
int32_t planner_update(TrapezoidPlanner_t *p) {
    int32_t dist_remaining = p->target_pos - p->current_pos;

    if (dist_remaining == 0 && (p->current_vel_fp >> FP_SHIFT) == 0) {
        p->current_vel_fp = 0;
        p->is_moving = false;
        return p->current_pos;
    }

    p->is_moving = true;
    int32_t dir = (dist_remaining > 0) ? 1 : -1;
    int32_t abs_dist = abs(dist_remaining);

    // Velocity delta per tick: dv = a * dt_us / 1,000,000
    int32_t dv_fp = (int32_t)(((int64_t)p->accel_fp * p->dt_us) / 1000000LL);
    if (dv_fp < 1) dv_fp = 1;

    // Stopping distance in steps: d_stop = v^2 / (2 * a)
    int64_t vel_steps = (int64_t)abs(p->current_vel_fp) >> FP_SHIFT;
    int64_t acc_steps = (int64_t)(p->accel_fp >> FP_SHIFT);
    int32_t stop_dist = (acc_steps > 0) ? (int32_t)((vel_steps * vel_steps) / (2 * acc_steps)) : 0;

    if (abs_dist <= stop_dist) {
        // Deceleration phase
        if (p->current_vel_fp > 0) {
            p->current_vel_fp -= dv_fp;
            if (p->current_vel_fp < dv_fp) p->current_vel_fp = dv_fp;
        } else {
            p->current_vel_fp += dv_fp;
            if (p->current_vel_fp > -dv_fp) p->current_vel_fp = -dv_fp;
        }
    } else {
        // Acceleration or Cruise phase
        int32_t target_vel_fp = dir * p->max_vel_fp;
        if (p->current_vel_fp < target_vel_fp) {
            p->current_vel_fp += dv_fp;
            if (p->current_vel_fp > target_vel_fp) p->current_vel_fp = target_vel_fp;
        } else if (p->current_vel_fp > target_vel_fp) {
            p->current_vel_fp -= dv_fp;
            if (p->current_vel_fp < target_vel_fp) p->current_vel_fp = target_vel_fp;
        }
    }

    // Integrate position: dx = v * dt
    static int64_t pos_accum_fp = 0;
    pos_accum_fp += ((int64_t)p->current_vel_fp * p->dt_us) / 1000000LL;

    int32_t step_delta = (int32_t)(pos_accum_fp >> FP_SHIFT);
    if (step_delta != 0) {
        pos_accum_fp -= ((int64_t)step_delta << FP_SHIFT);
        // Prevent overshooting target on the final tick
        if (abs(step_delta) >= abs_dist) {
            p->current_pos = p->target_pos;
            p->current_vel_fp = 0;
            pos_accum_fp = 0;
            p->is_moving = false;
        } else {
            p->current_pos += step_delta;
        }
    }

    return p->current_pos;
}

void pid_init(FixedPID_t *pid, int32_t kp_fp, int32_t ki_fp, int32_t kd_fp, int32_t out_limit) {
    pid->kp_fp          = kp_fp;
    pid->ki_fp          = ki_fp;
    pid->kd_fp          = kd_fp;
    pid->integral_fp    = 0;
    pid->integral_limit = out_limit << FP_SHIFT;
    pid->prev_error     = 0;
    pid->output_limit   = out_limit;
}

/*
 * Computes closed-loop PID correction in Q16.16 fixed-point math.
 */
int32_t pid_compute(FixedPID_t *pid, int32_t setpoint, int32_t measured) {
    int32_t error = setpoint - measured;

    // Proportional term
    int64_t p_term = (int64_t)pid->kp_fp * error;

    // Integral term with anti-windup clamping
    pid->integral_fp += (int32_t)((int64_t)pid->ki_fp * error);
    if (pid->integral_fp > pid->integral_limit)  pid->integral_fp = pid->integral_limit;
    if (pid->integral_fp < -pid->integral_limit) pid->integral_fp = -pid->integral_limit;

    // Derivative term
    int32_t derivative = error - pid->prev_error;
    int64_t d_term = (int64_t)pid->kd_fp * derivative;
    pid->prev_error = error;

    // Sum and shift back from Q16.16 to integer output
    int32_t output = (int32_t)((p_term + pid->integral_fp + d_term) >> FP_SHIFT);

    if (output > pid->output_limit)  output = pid->output_limit;
    if (output < -pid->output_limit) output = -pid->output_limit;

    return output;
}
