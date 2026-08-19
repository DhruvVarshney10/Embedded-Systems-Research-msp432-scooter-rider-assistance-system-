#include "app/perception.h"
#include "ras_config.h"
#include "util/mathutil.h"

#include <math.h>
#include <stddef.h>

void perception_init(perception_t *pc)
{
    attitude_kf_init(&pc->attitude);
    nav_kf_init(&pc->nav);
    range_kf_init(&pc->range);
    vision_init(&pc->vision);

    pc->prev_vert_accel = 0.0f;
    pc->prev_vert_valid = false;
    pc->last_imu_ms     = 0u;
    pc->last_gps_ms     = 0u;
    pc->last_range_ms   = 0u;
    pc->last_vision_ms  = 0u;
    pc->imu_faults      = 0u;
    pc->have_imu        = false;
}

void perception_on_imu(perception_t *pc, const ras_imu_sample_t *imu,
                       ras_perception_t *snap)
{
    if (!imu->valid) {
        pc->imu_faults++;
        return;
    }

    float dt;
    if (pc->last_imu_ms == 0u) {
        dt = RAS_DT_IMU;
    } else {
        dt = (float)ras_elapsed(imu->t_ms, pc->last_imu_ms) * 0.001f;
    }
    pc->last_imu_ms = imu->t_ms;
    pc->have_imu    = true;
    if (dt <= 0.0f) {
        dt = RAS_DT_IMU;
    }

    ras_attitude_t att;
    attitude_kf_step(&pc->attitude, imu, dt, &att);

    /* Gravity-compensated linear acceleration in the body frame. */
    float lon, lat, vert;
    attitude_remove_gravity(&att, imu->ax, imu->ay, imu->az, &lon, &lat, &vert);

    /* Vertical jerk drives early pothole detection. */
    float jerk = 0.0f;
    if (pc->prev_vert_valid && dt > 0.0f) {
        jerk = (vert - pc->prev_vert_accel) / dt;
    }
    pc->prev_vert_accel = vert;
    pc->prev_vert_valid = true;

    /* Feed the nav filter with horizontal accel rotated into the tangent
     * plane by heading. */
    const float ch = cosf(att.yaw), sh = sinf(att.yaw);
    const float accel_n = lon * ch - lat * sh;
    const float accel_e = lon * sh + lat * ch;
    nav_kf_predict(&pc->nav, accel_n, accel_e, imu->t_ms);

    if (snap != NULL) {
        snap->imu        = *imu;
        snap->attitude   = att;
        snap->long_accel = lon;
        snap->lat_accel  = lat;
        snap->vert_accel = vert;
        snap->vert_jerk  = jerk;
        snap->t_ms       = imu->t_ms;
    }
}

void perception_on_gps(perception_t *pc, const ras_gps_fix_t *fix)
{
    if (nav_kf_update_gps(&pc->nav, fix)) {
        pc->last_gps_ms = fix->t_ms;
        if (fix->fix_valid && fix->speed_mps > 2.0f) {
            attitude_kf_apply_course(&pc->attitude,
                                     fix->course_deg * RAS_DEG2RAD,
                                     fix->speed_mps);
        }
    }
}

void perception_on_range(perception_t *pc, const ras_range_meas_t *meas,
                         ras_time_ms_t now_ms)
{
    range_kf_predict(&pc->range, now_ms);
    if (range_kf_update(&pc->range, meas)) {
        pc->last_range_ms = meas->t_ms;
    }
}

void perception_on_vision_byte(perception_t *pc, uint8_t byte,
                               ras_time_ms_t now_ms)
{
    if (vision_push(&pc->vision, byte, now_ms)) {
        pc->last_vision_ms = now_ms;
    }
}

void perception_snapshot(perception_t *pc, ras_perception_t *snap,
                         float battery_v, ras_time_ms_t now_ms)
{
    nav_kf_get_state(&pc->nav, &snap->nav, now_ms);
    range_kf_get(&pc->range, &snap->obstacle, now_ms);
    vision_get(&pc->vision, &snap->vision, now_ms);

    /* Prefer the GPS-fused speed; fall back to zero if nav has no origin. */
    snap->speed_mps = snap->nav.valid ? snap->nav.speed_mps : 0.0f;
    snap->battery_v = battery_v;
    snap->t_ms      = now_ms;

    /* Sensor health: the IMU is the one sensor we cannot operate without. */
    const bool imu_alive =
        pc->have_imu && (ras_elapsed(now_ms, pc->last_imu_ms) < RAS_SENSOR_TIMEOUT_MS);
    snap->sensors_ok = imu_alive;
}
