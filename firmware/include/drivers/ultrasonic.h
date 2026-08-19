/**
 * @file    ultrasonic.h
 * @brief   HC-SR04 style ultrasonic rangefinder with median pre-filtering.
 *
 * The driver owns the trigger cadence and converts the captured echo width to
 * a distance, rejecting out-of-band echoes and smoothing speckle with a short
 * running median before the value is handed to the range Kalman filter.
 */
#ifndef RAS_ULTRASONIC_H
#define RAS_ULTRASONIC_H

#include "ras_types.h"
#include "util/filters.h"

#include <stdbool.h>

typedef struct {
    median_t      median;
    float         temp_c;            /**< Ambient temp for speed-of-sound. */
    ras_time_ms_t last_trigger_ms;
    uint32_t      timeouts;
    uint32_t      readings;
    bool          waiting_echo;
} ultrasonic_t;

void ultrasonic_init(ultrasonic_t *u, float ambient_temp_c);

/** Issue a trigger pulse if enough time has elapsed since the last one. */
void ultrasonic_trigger(ultrasonic_t *u, ras_time_ms_t now_ms);

/** Collect the latest echo (if any) into a range measurement. */
bool ultrasonic_read(ultrasonic_t *u, ras_range_meas_t *out, ras_time_ms_t now_ms);

/** Speed of sound in air, temperature compensated, m/s. */
float ultrasonic_speed_of_sound(float temp_c);

#endif /* RAS_ULTRASONIC_H */
