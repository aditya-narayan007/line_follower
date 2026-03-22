/*
 * Autonomous Line Follower Bot — Main Controller
 * Platform : ATmega328P / Arduino Uno
 * Frequency: 16 MHz
 * Author   : Line Follower Bot Project
 */

#include <avr/io.h>
#include <util/delay.h>
#include "ir_sensor.h"
#include "motor.h"
#include "pid.h"

/* ── Tuning constants ─────────────────────────── */
#define BASE_SPEED    200   // Base PWM (0–255)
#define KP           30    // Proportional gain
#define KD           10    // Derivative gain
#define LOOP_DELAY_US 1000  // 1 ms loop period

/* ── Globals ──────────────────────────────────── */
static int8_t last_error = 0;

int main(void) {
    motor_init();    // Configure Timer1 PWM on PD5/PD6
    ir_init();      // Set sensor pins as inputs with pull-ups
    pid_init();     // Clear integral accumulator

    while (1) {
        /* 1. Read IR array → 6-bit sensor map */
        uint8_t sensor_map = ir_read_all();

        /* 2. Compute signed error from weighted centroid */
        int8_t error = ir_compute_error(sensor_map);

        /* 3. PD correction */
        int16_t correction = (KP * error)
                           + (KD * (error - last_error));
        last_error = error;

        /* 4. Clamp motor PWM values to [0, 255] */
        int16_t left_pwm  = clamp(BASE_SPEED + correction, 0, 255);
        int16_t right_pwm = clamp(BASE_SPEED - correction, 0, 255);

        /* 5. Special case: all sensors off — lost line */
        if (sensor_map == 0x00) {
            /* Spin toward last known direction */
            motor_set(last_error > 0 ? 60 : 180,
                      last_error > 0 ? 180 : 60);
        } else {
            motor_set(left_pwm, right_pwm);
        }

        _delay_us(LOOP_DELAY_US);
    }
    return 0;
}