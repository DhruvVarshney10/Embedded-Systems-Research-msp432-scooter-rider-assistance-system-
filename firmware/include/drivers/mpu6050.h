/**
 * @file    mpu6050.h
 * @brief   InvenSense MPU-6050 six-axis IMU driver (I2C).
 *
 * Handles register configuration, bias calibration during a known-stationary
 * window, and conversion of raw counts to SI units in the firmware body frame
 * (x forward, y right, z down). The axis remap in mpu6050.c is the single
 * place where the physical mounting orientation is expressed.
 */
#ifndef RAS_MPU6050_H
#define RAS_MPU6050_H

#include "ras_types.h"

#include <stdbool.h>
#include <stdint.h>

#define MPU6050_ADDR_LOW   0x68u   /**< AD0 = 0 */
#define MPU6050_ADDR_HIGH  0x69u   /**< AD0 = 1 */

typedef struct {
    uint8_t addr;
    float   accel_scale;        /**< LSB -> m/s^2 */
    float   gyro_scale;         /**< LSB -> rad/s */
    float   bias_ax, bias_ay, bias_az;   /**< m/s^2, removed after cal */
    float   bias_gx, bias_gy, bias_gz;   /**< rad/s */
    bool    calibrated;
    bool    present;
    uint32_t error_count;
    uint32_t consecutive_errors;
} mpu6050_t;

/** Probe the device (WHO_AM_I) and apply the configured full-scale ranges. */
bool mpu6050_init(mpu6050_t *dev, uint8_t addr);

/** Read one converted, bias-corrected, axis-remapped sample. */
bool mpu6050_read(mpu6050_t *dev, ras_imu_sample_t *out);

/**
 * @brief Estimate gyro (and residual accel) bias from @p samples taken while
 *        the vehicle is verified stationary. Rejects the attempt and returns
 *        false if motion is detected during the window.
 */
bool mpu6050_calibrate(mpu6050_t *dev, uint16_t samples);

/** True once WHO_AM_I matched and configuration was written back. */
bool mpu6050_is_present(const mpu6050_t *dev);

#endif /* RAS_MPU6050_H */
