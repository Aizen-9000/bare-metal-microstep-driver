#include <stdio.h>
#include <stdlib.h>
#include <assert.h>
#include "../src/motion_profile.h"

int main(void) {
    printf("Testing Q16.16 Trapezoidal Ramp & Fixed-Point PID...\n");

    // 1. Test Trapezoidal Motion Planner (Max 2000 steps/s, Accel 4000 steps/s^2, 1ms tick)
    TrapezoidPlanner_t planner;
    planner_init(&planner, 2000, 4000, 1000);
    planner_set_target(&planner, 2000);

    int32_t peak_vel = 0;
    uint32_t ticks = 0;

    while (planner.is_moving && ticks < 5000) {
        planner_update(&planner);
        int32_t vel = planner.current_vel_fp >> FP_SHIFT;
        if (vel > peak_vel) peak_vel = vel;
        ticks++;
    }

    assert(planner.current_pos == 2000);
    assert(peak_vel > 1900 && peak_vel <= 2000);
    printf("[PASS] Trapezoid planner reached exact target %d in %u ms (Peak Vel: %d steps/s).\n",
           planner.current_pos, ticks, peak_vel);

    // 2. Test Fixed-Point PID Convergence
    FixedPID_t pid;
    // Kp = 1.5 (98304), Ki = 0.25 (16384), Kd = 0.5 (32768), Max Output = 255
    pid_init(&pid, 98304, 16384, 32768, 255);

    int32_t measured = 0;
    int32_t setpoint = 500;
    for (int i = 0; i < 60; i++) {
        int32_t control = pid_compute(&pid, setpoint, measured);
        measured += (control >> 1); // Simulated plant response
    }

    assert(abs(setpoint - measured) <= 2);
    printf("[PASS] Q16.16 PID converged to %d (Target: %d, Steady-State Error: %d).\n",
           measured, setpoint, abs(setpoint - measured));

    return EXIT_SUCCESS;
}
