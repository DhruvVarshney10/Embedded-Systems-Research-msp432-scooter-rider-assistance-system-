#include "drivers/mpu6050.h"
#include "hal/hal.h"
#include "ras_config.h"
#include "util/mathutil.h"

#include <math.h>

/* Register map (subset used here). */
#define REG_SMPLRT_DIV   0x19u
#define REG_CONFIG       0x1Au
#define REG_GYRO_CONFIG  0x1Bu
#define REG_ACCEL_CONFIG 0x1Cu
#define REG_ACCEL_XOUT_H 0x3Bu
#define REG_PWR_MGMT_1   0x6Bu
#define REG_WHO_AM_I     0x75u
#define MPU6050_WHOAMI   0x68u

static bool write_reg(mpu6050_t *dev, uint8_t reg, uint8_t val)
{
    const uint8_t buf[2] = { reg, val };
    return hal_i2c_write(dev->addr, buf, 2u) == HAL_I2C_OK;
}

static bool read_regs(mpu6050_t *dev, uint8_t reg, uint8_t *dst, size_t n)
{
    return hal_i2c_write_read(dev->addr, &reg, 1u, dst, n) == HAL_I2C_OK;
}

static float accel_scale_for(int fs_g)
{
    /* Full-scale count is 32768; convert g -> m/s^2. */
    return ((float)fs_g / 32768.0f) * RAS_G;
}

static float gyro_scale_for(int fs_dps)
{
    return ((float)fs_dps / 32768.0f) * RAS_DEG2RAD;
}

bool mpu6050_init(mpu6050_t *dev, uint8_t addr)
{
    dev->addr               = addr;
    dev->calibrated         = false;
    dev->present            = false;
    dev->error_count        = 0u;
    dev->consecutive_errors = 0u;
    dev->bias_ax = dev->bias_ay = dev->bias_az = 0.0f;
    dev->bias_gx = dev->bias_gy = dev->bias_gz = 0.0f;
    dev->accel_scale = accel_scale_for(RAS_IMU_ACCEL_FS_G);
    dev->gyro_scale  = gyro_scale_for(RAS_IMU_GYRO_FS_DPS);

    uint8_t who = 0u;
    if (!read_regs(dev, REG_WHO_AM_I, &who, 1u) || who != MPU6050_WHOAMI) {
        return false;
    }

    /* Wake up, select the best clock (gyro X PLL), configure DLPF + ranges. */
    const uint8_t accel_cfg = (uint8_t)((RAS_IMU_ACCEL_FS_G == 2)  ? 0u :
                                        (RAS_IMU_ACCEL_FS_G == 4)  ? 1u :
                                        (RAS_IMU_ACCEL_FS_G == 8)  ? 2u : 3u) << 3;
    const uint8_t gyro_cfg  = (uint8_t)((RAS_IMU_GYRO_FS_DPS == 250)  ? 0u :
                                        (RAS_IMU_GYRO_FS_DPS == 500)  ? 1u :
                                        (RAS_IMU_GYRO_FS_DPS == 1000) ? 2u : 3u) << 3;

    bool ok = true;
    ok = ok && write_reg(dev, REG_PWR_MGMT_1, 0x01u);
    hal_delay_ms(50u);
    ok = ok && write_reg(dev, REG_SMPLRT_DIV, 0x04u);       /* 1 kHz / 5 = 200 Hz */
    ok = ok && write_reg(dev, REG_CONFIG,      RAS_IMU_DLPF_CFG);
    ok = ok && write_reg(dev, REG_GYRO_CONFIG, gyro_cfg);
    ok = ok && write_reg(dev, REG_ACCEL_CONFIG, accel_cfg);

    dev->present = ok;
    return ok;
}

static bool read_raw(mpu6050_t *dev, int16_t raw[7])
{
    uint8_t buf[14];
    if (!read_regs(dev, REG_ACCEL_XOUT_H, buf, sizeof(buf))) {
        dev->error_count++;
        dev->consecutive_errors++;
        return false;
    }
    dev->consecutive_errors = 0u;
    for (uint8_t i = 0u; i < 7u; i++) {
        raw[i] = (int16_t)(((uint16_t)buf[2u * i] << 8) | buf[2u * i + 1u]);
    }
    return true;
}

bool mpu6050_read(mpu6050_t *dev, ras_imu_sample_t *out)
{
    int16_t raw[7];
    out->valid = false;
    if (!dev->present || !read_raw(dev, raw)) {
        return false;
    }

    /* raw layout: ax ay az temp gx gy gz, in the sensor's own axes. */
    const float sax = (float)raw[0] * dev->accel_scale;
    const float say = (float)raw[1] * dev->accel_scale;
    const float saz = (float)raw[2] * dev->accel_scale;
    const float sgx = (float)raw[4] * dev->gyro_scale;
    const float sgy = (float)raw[5] * dev->gyro_scale;
    const float sgz = (float)raw[6] * dev->gyro_scale;

    /* --- Mounting remap -------------------------------------------------
     * Board is mounted with the sensor +X pointing forward, +Y to the left,
     * +Z up. Firmware frame is x fwd, y right, z down, so y and z flip. This
     * is the ONE place orientation lives; change it here if the board moves. */
    out->ax =  sax;
    out->ay = -say;
    out->az = -saz;
    out->gx =  sgx;
    out->gy = -sgy;
    out->gz = -sgz;

    /* Remove calibrated bias. */
    out->ax -= dev->bias_ax;
    out->ay -= dev->bias_ay;
    out->az -= dev->bias_az;
    out->gx -= dev->bias_gx;
    out->gy -= dev->bias_gy;
    out->gz -= dev->bias_gz;

    out->temp_c = (float)raw[3] / 340.0f + 36.53f;
    out->t_ms   = hal_millis();
    out->valid  = true;
    return true;
}

bool mpu6050_calibrate(mpu6050_t *dev, uint16_t samples)
{
    if (!dev->present || samples == 0u) {
        return false;
    }

    double sax = 0.0, say = 0.0, saz = 0.0;
    double sgx = 0.0, sgy = 0.0, sgz = 0.0;
    float  min_mag = 1.0e9f, max_mag = 0.0f;

    /* Zero existing bias so we measure the true offset. */
    dev->bias_ax = dev->bias_ay = dev->bias_az = 0.0f;
    dev->bias_gx = dev->bias_gy = dev->bias_gz = 0.0f;

    uint16_t got = 0u;
    for (uint16_t i = 0u; i < samples; i++) {
        ras_imu_sample_t s;
        if (!mpu6050_read(dev, &s)) {
            hal_delay_ms(2u);
            continue;
        }
        const float mag = sqrtf(s.ax * s.ax + s.ay * s.ay + s.az * s.az);
        min_mag = ras_minf(min_mag, mag);
        max_mag = ras_maxf(max_mag, mag);
        /* Reject the window if the gyro sees real motion. */
        if (ras_absf(s.gx) > RAS_IMU_STATIONARY_GYR_TOL ||
            ras_absf(s.gy) > RAS_IMU_STATIONARY_GYR_TOL ||
            ras_absf(s.gz) > RAS_IMU_STATIONARY_GYR_TOL) {
            return false;
        }
        sax += s.ax; say += s.ay; saz += s.az;
        sgx += s.gx; sgy += s.gy; sgz += s.gz;
        got++;
        hal_delay_ms(2u);
    }

    if (got < (samples / 2u)) {
        return false;                       /* too many dropped reads */
    }
    if ((max_mag - min_mag) > RAS_IMU_STATIONARY_ACC_TOL) {
        return false;                       /* accel wobbled: not stationary */
    }

    const float inv = 1.0f / (float)got;
    dev->bias_gx = (float)(sgx * inv);
    dev->bias_gy = (float)(sgy * inv);
    dev->bias_gz = (float)(sgz * inv);

    /* Accel bias: subtract measured mean, then add back the 1 g we expect on
     * the down axis so a level, correct sensor reads (0,0,+g) minus gravity. */
    dev->bias_ax = (float)(sax * inv);
    dev->bias_ay = (float)(say * inv);
    dev->bias_az = (float)(saz * inv) - RAS_G;

    dev->calibrated = true;
    return true;
}

bool mpu6050_is_present(const mpu6050_t *dev)
{
    return dev->present;
}
