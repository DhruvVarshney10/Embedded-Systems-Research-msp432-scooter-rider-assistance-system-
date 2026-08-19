/**
 * @file    perception.h
 * @brief   Sensor-fusion coordinator: owns the three Kalman filters and turns
 *          raw driver output into the single perception snapshot the hazard
 *          FSM consumes.
 *
 * Responsibilities:
 *   - drive the attitude filter at the IMU rate and derive gravity-compensated
 *     linear acceleration and vertical jerk;
 *   - drive the navigation filter, feeding it IMU-derived horizontal
 *     acceleration between GPS fixes and course-aiding the yaw;
 *   - drive the range filter from ultrasonic (and optional IR) measurements;
 *   - track sensor liveness and raise the sensor-fault flag.
 */
#ifndef RAS_PERCEPTION_H
#define RAS_PERCEPTION_H

#include "fusion/attitude_kf.h"
#include "fusion/nav_kf.h"
#include "drivers/vision.h"
#include "fusion/range_kf.h"
#include "ras_types.h"

#include <stdbool.h>

typedef struct {
    attitude_kf_t attitude;
    nav_kf_t      nav;
    range_kf_t    range;
    vision_t      vision;

    float         prev_vert_accel;
    bool          prev_vert_valid;
    ras_time_ms_t last_imu_ms;
    ras_time_ms_t last_gps_ms;
    ras_time_ms_t last_range_ms;
    ras_time_ms_t last_vision_ms;
    uint32_t      imu_faults;
    bool          have_imu;
} perception_t;

void perception_init(perception_t *pc);

/** Fold in a new IMU sample (attitude + nav prediction + linear accel). */
void perception_on_imu(perception_t *pc, const ras_imu_sample_t *imu,
                       ras_perception_t *snap);

/** Fold in a new GPS fix (nav update + yaw course aiding). */
void perception_on_gps(perception_t *pc, const ras_gps_fix_t *fix);

/** Fold in a new obstacle measurement (range predict + update). */
void perception_on_range(perception_t *pc, const ras_range_meas_t *meas,
                         ras_time_ms_t now_ms);

/** Feed one byte of the vision co-processor stream. */
void perception_on_vision_byte(perception_t *pc, uint8_t byte,
                               ras_time_ms_t now_ms);

/** Assemble the full snapshot at the control rate. */
void perception_snapshot(perception_t *pc, ras_perception_t *snap,
                         float battery_v, ras_time_ms_t now_ms);

#endif /* RAS_PERCEPTION_H */
