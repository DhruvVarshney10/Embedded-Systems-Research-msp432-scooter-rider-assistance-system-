#include "sim/imu_model.h"
#include "ras_config.h"
#include "util/mathutil.h"

#include <string.h>

#define REG_ACCEL_XOUT_H 0x3Bu
#define REG_WHO_AM_I     0x75u

void imu_model_init(imu_model_t *m)
{
    memset(m, 0, sizeof(*m));
    m->regs[REG_WHO_AM_I] = 0x68u;
    /* Level and stationary: (0,0,+g) minus nothing -> down axis reads +g. */
    m->ax = 0.0f; m->ay = 0.0f; m->az = RAS_G;
    m->gx = 0.0f; m->gy = 0.0f; m->gz = 0.0f;
}

void imu_model_set_motion(imu_model_t *m,
                          float lon_a, float lat_a, float vert_a,
                          float gx, float gy, float gz)
{
    /* Firmware frame: x fwd, y right, z down. At rest the accelerometer reads
     * specific force = a_linear - g, and gravity points +z (down), so the
     * sensor sees -g on z... but the driver remaps to +g on the down axis.
     * Here we model the *post-remap* body reading the driver expects: down
     * axis carries +g plus the vertical linear term. */
    m->ax = lon_a;
    m->ay = lat_a;
    m->az = RAS_G + vert_a;
    m->gx = gx; m->gy = gy; m->gz = gz;
}

/* Encode the model's SI motion back into raw sensor counts, undoing the axis
 * remap the driver applies (y and z are negated by mpu6050.c). */
static void fill_burst(const imu_model_t *m, uint8_t *r)
{
    const float accel_lsb_per_ms2 =
        32768.0f / ((float)RAS_IMU_ACCEL_FS_G * RAS_G);
    const float gyro_lsb_per_rads =
        32768.0f / ((float)RAS_IMU_GYRO_FS_DPS * RAS_DEG2RAD);

    /* driver: out.ax=sax; out.ay=-say; out.az=-saz -> so sensor raw =
     * (ax, -ay, -az) in sensor axes. */
    const int16_t rax = (int16_t)(m->ax        * accel_lsb_per_ms2);
    const int16_t ray = (int16_t)(-m->ay       * accel_lsb_per_ms2);
    const int16_t raz = (int16_t)(-m->az       * accel_lsb_per_ms2);
    const int16_t rgx = (int16_t)(m->gx        * gyro_lsb_per_rads);
    const int16_t rgy = (int16_t)(-m->gy       * gyro_lsb_per_rads);
    const int16_t rgz = (int16_t)(-m->gz       * gyro_lsb_per_rads);
    const int16_t rt  = (int16_t)((25.0f - 36.53f) * 340.0f);

    const int16_t vals[7] = { rax, ray, raz, rt, rgx, rgy, rgz };
    for (int i = 0; i < 7; i++) {
        r[2 * i]     = (uint8_t)((uint16_t)vals[i] >> 8);
        r[2 * i + 1] = (uint8_t)((uint16_t)vals[i] & 0xFFu);
    }
}

hal_i2c_status_t imu_model_i2c(imu_model_t *m, uint8_t addr,
                               const uint8_t *w, size_t wlen,
                               uint8_t *r, size_t rlen)
{
    if (addr != 0x68u && addr != 0x69u) {
        return HAL_I2C_NACK;
    }

    /* Write-then-read: first byte of w is the register pointer. */
    if (w != NULL && wlen >= 1u) {
        const uint8_t reg = w[0];
        if (wlen >= 2u && r == NULL) {
            /* Register write. */
            if (reg < sizeof(m->regs)) {
                m->regs[reg] = w[1];
            }
            return HAL_I2C_OK;
        }
        if (r != NULL) {
            if (reg == REG_ACCEL_XOUT_H && rlen >= 14u) {
                fill_burst(m, r);
                return HAL_I2C_OK;
            }
            for (size_t i = 0u; i < rlen; i++) {
                r[i] = ((reg + i) < sizeof(m->regs)) ? m->regs[reg + i] : 0u;
            }
            return HAL_I2C_OK;
        }
    }
    if (r != NULL) {
        memset(r, 0, rlen);
    }
    return HAL_I2C_OK;
}
