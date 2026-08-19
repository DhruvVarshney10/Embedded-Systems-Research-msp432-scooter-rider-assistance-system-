/**
 * @file    health.h
 * @brief   Power-on self-test (POST) and continuous built-in test (CBIT).
 *
 * POST runs once at boot and gates the transition out of RAS_MODE_INIT: the
 * IMU must answer, calibration must succeed on a stationary vehicle, and the
 * battery must be above the critical threshold. CBIT runs every second and
 * degrades the system to FAULT if a sensor goes silent, the I2C bus wedges, or
 * the battery collapses.
 */
#ifndef RAS_HEALTH_H
#define RAS_HEALTH_H

#include "drivers/mpu6050.h"
#include "ras_types.h"

#include <stdbool.h>
#include <stdint.h>

typedef enum {
    POST_PASS = 0,
    POST_FAIL_IMU_ABSENT,
    POST_FAIL_IMU_CAL,
    POST_FAIL_BATTERY,
    POST_FAIL_MOTION
} post_result_t;

typedef struct {
    post_result_t post;
    bool          imu_ok;
    bool          gps_ok;
    bool          battery_ok;
    bool          bus_ok;
    uint32_t      cbit_failures;
    float         battery_v;
} health_t;

void          health_init(health_t *h);
post_result_t health_run_post(health_t *h, mpu6050_t *imu, float battery_v);
/** @return false if the system should drop to FAULT. */
bool          health_run_cbit(health_t *h, const mpu6050_t *imu,
                              bool imu_fresh, bool gps_fresh, float battery_v);
const char   *health_post_name(post_result_t r);

#endif /* RAS_HEALTH_H */
