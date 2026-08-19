#include "app/health.h"
#include "ras_config.h"

void health_init(health_t *h)
{
    h->post          = POST_FAIL_IMU_ABSENT;
    h->imu_ok        = false;
    h->gps_ok        = false;
    h->battery_ok    = false;
    h->bus_ok        = false;
    h->cbit_failures = 0u;
    h->battery_v     = 0.0f;
}

post_result_t health_run_post(health_t *h, mpu6050_t *imu, float battery_v)
{
    h->battery_v = battery_v;

    if (battery_v < RAS_BATTERY_CRIT_V) {
        h->battery_ok = false;
        h->post = POST_FAIL_BATTERY;
        return h->post;
    }
    h->battery_ok = true;

    if (!mpu6050_is_present(imu)) {
        h->imu_ok = false;
        h->post = POST_FAIL_IMU_ABSENT;
        return h->post;
    }
    h->imu_ok = true;

    /* Calibrate against a stationary vehicle; motion aborts the POST so a
     * rider cannot arm the system while already moving. */
    if (!mpu6050_calibrate(imu, RAS_IMU_CAL_SAMPLES)) {
        h->post = POST_FAIL_MOTION;
        return h->post;
    }

    h->bus_ok = true;
    h->post   = POST_PASS;
    return h->post;
}

bool health_run_cbit(health_t *h, const mpu6050_t *imu,
                     bool imu_fresh, bool gps_fresh, float battery_v)
{
    bool healthy = true;
    h->battery_v = battery_v;

    h->imu_ok = imu_fresh && (imu->consecutive_errors < RAS_MAX_CONSEC_I2C_ERRORS);
    if (!h->imu_ok) {
        healthy = false;
    }

    h->bus_ok = imu->consecutive_errors < RAS_MAX_CONSEC_I2C_ERRORS;
    if (!h->bus_ok) {
        healthy = false;
    }

    /* GPS loss degrades navigation but is survivable (dead reckoning), so it
     * is recorded but does not by itself force FAULT. */
    h->gps_ok = gps_fresh;

    h->battery_ok = battery_v > RAS_BATTERY_CRIT_V;
    if (!h->battery_ok) {
        healthy = false;
    }

    if (!healthy) {
        h->cbit_failures++;
    }
    return healthy;
}

const char *health_post_name(post_result_t r)
{
    switch (r) {
    case POST_PASS:             return "PASS";
    case POST_FAIL_IMU_ABSENT:  return "IMU_ABSENT";
    case POST_FAIL_IMU_CAL:     return "IMU_CAL";
    case POST_FAIL_BATTERY:     return "BATTERY_LOW";
    case POST_FAIL_MOTION:      return "MOTION_DURING_POST";
    default:                    return "?";
    }
}
