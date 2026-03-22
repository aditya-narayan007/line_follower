/*
 * ir_sensor.h — 6-element IR Reflectance Sensor Array
 * Sensors connected to PC0–PC5 (ADC0–ADC5 / A0–A5)
 * Digital threshold: LOW = on track (dark), HIGH = off track (light)
 */
#ifndef IR_SENSOR_H
#define IR_SENSOR_H

#include <avr/io.h>
#include <stdint.h>

#define NUM_SENSORS  6

/* Sensor weights: left-most = -5, right-most = +5 */
static const int8_t SENSOR_WEIGHT[NUM_SENSORS] =
    { -5, -3, -1, 1, 3, 5 };

static inline void ir_init(void) {
    /* PC0–PC5 as inputs, pull-ups enabled */
    DDRC  &= ~0x3F;
    PORTC |=  0x3F;
}

/* Returns 6-bit map: bit i = 1 if sensor i detects black track */
static inline uint8_t ir_read_all(void) {
    uint8_t raw = PINC & 0x3F;
    /* Active-low sensors: invert to get 1 = on track */
    return (~raw) & 0x3F;
}

/*
 * Weighted centroid error:
 *   error = Σ(weight_i * sensor_i) / Σ(sensor_i)
 * Returns 0 for centered, negative for left-biased,
 * positive for right-biased.
 */
static inline int8_t ir_compute_error(uint8_t sensor_map) {
    int16_t weighted_sum = 0;
    uint8_t active_count = 0;

    for (uint8_t i = 0; i < NUM_SENSORS; i++) {
        if (sensor_map & (1 << i)) {
            weighted_sum += SENSOR_WEIGHT[i];
            active_count++;
        }
    }
    if (active_count == 0) return 0;
    return (int8_t)(weighted_sum / active_count);
}

#endif /* IR_SENSOR_H */