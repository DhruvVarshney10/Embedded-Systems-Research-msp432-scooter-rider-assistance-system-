/**
 * @file    imu_model.h
 * @brief   Behavioural MPU-6050 register model used by the SIL harness and the
 *          driver unit tests.
 *
 * It answers WHO_AM_I, stores configuration writes, and synthesises the 14-byte
 * burst at ACCEL_XOUT_H from a commanded body-frame motion so the real
 * mpu6050.c driver can be exercised bit-for-bit without hardware.
 */
#ifndef RAS_IMU_MODEL_H
#define RAS_IMU_MODEL_H

#include "hal/hal.h"

#include <stddef.h>
#include <stdint.h>

typedef struct {
    uint8_t regs[128];
    /* Commanded motion in the firmware body frame, SI units. */
    float   ax, ay, az;    /* specific force incl. gravity, m/s^2 */
    float   gx, gy, gz;    /* rad/s */
} imu_model_t;

void            imu_model_init(imu_model_t *m);
/** Set the specific force and angular rate the model should report. Gravity
 *  is added internally on the down axis; pass linear accel only. */
void            imu_model_set_motion(imu_model_t *m,
                                     float lon_a, float lat_a, float vert_a,
                                     float gx, float gy, float gz);
/** I2C transaction handler compatible with hal_sim_set_i2c_hook(). */
hal_i2c_status_t imu_model_i2c(imu_model_t *m, uint8_t addr,
                               const uint8_t *w, size_t wlen,
                               uint8_t *r, size_t rlen);

#endif /* RAS_IMU_MODEL_H */
