/*
 * motor.h — DC Motor PWM Driver
 * Uses Timer1 (16-bit) in Fast PWM mode.
 * Left motor: OC1A (PB1/D9)
 * Right motor: OC1B (PB2/D10)
 */
#ifndef MOTOR_H
#define MOTOR_H

#include <avr/io.h>
#include <stdint.h>

/* Motor direction control pins (L298N IN1–IN4) */
#define MOTOR_DDR   DDRD
#define MOTOR_PORT  PORTD
#define L_IN1  PD4
#define L_IN2  PD5
#define R_IN3  PD6
#define R_IN4  PD7

static inline void motor_init(void) {
    /* Direction pins as outputs */
    MOTOR_DDR |= (1 << L_IN1) | (1 << L_IN2)
                | (1 << R_IN3) | (1 << R_IN4);

    /* Set forward direction */
    MOTOR_PORT = (1 << L_IN1) | (1 << R_IN3);

    /* Timer1: Fast PWM, 8-bit, non-inverting, prescaler /8 → ~7.8kHz */
    DDRB  |=  (1 << PB1) | (1 << PB2);
    TCCR1A = (1 << COM1A1) | (1 << COM1B1)
           | (1 << WGM10);
    TCCR1B = (1 << WGM12) | (1 << CS11);
}

/* Write PWM duty cycle to both motors */
static inline void motor_set(uint8_t left, uint8_t right) {
    OCR1A = left;
    OCR1B = right;
}

/* Stop both motors */
static inline void motor_stop(void) {
    OCR1A = 0;
    OCR1B = 0;
}

#endif /* MOTOR_H */