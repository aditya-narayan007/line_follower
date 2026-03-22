/*
 * pid.h — Lightweight PID Controller
 * Used as PD in main (KI = 0 for line following).
 * Full PID available if integral windup needs addressing.
 */
#ifndef PID_H
#define PID_H

#include <stdint.h>

typedef struct {
    float   kp, ki, kd;
    float   integral;
    int8_t  prev_error;
    float   integral_limit;
} PIDController;

static PIDController pid_ctrl;

static inline void pid_init(void) {
    pid_ctrl.kp             = 30.0f;
    pid_ctrl.ki             = 0.0f;   // Set > 0 to correct steady-state drift
    pid_ctrl.kd             = 10.0f;
    pid_ctrl.integral       = 0.0f;
    pid_ctrl.prev_error     = 0;
    pid_ctrl.integral_limit = 100.0f; // Anti-windup clamp
}

/* Compute PID output for a given error */
static inline int16_t pid_compute(int8_t error) {
    /* Proportional */
    float p = pid_ctrl.kp * error;

    /* Integral with anti-windup */
    pid_ctrl.integral += error;
    if (pid_ctrl.integral >  pid_ctrl.integral_limit)
        pid_ctrl.integral =  pid_ctrl.integral_limit;
    if (pid_ctrl.integral < -pid_ctrl.integral_limit)
        pid_ctrl.integral = -pid_ctrl.integral_limit;
    float i = pid_ctrl.ki * pid_ctrl.integral;

    /* Derivative */
    float d = pid_ctrl.kd
            * (error - pid_ctrl.prev_error);
    pid_ctrl.prev_error = error;

    return (int16_t)(p + i + d);
}

/* Clamp helper */
static inline int16_t clamp(int16_t v,
                              int16_t lo,
                              int16_t hi) {
    if (v < lo) return lo;
    if (v > hi) return hi;
    return v;
}

#endif /* PID_H */