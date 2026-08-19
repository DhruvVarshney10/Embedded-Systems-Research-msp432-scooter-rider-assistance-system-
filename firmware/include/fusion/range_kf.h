/**
 * @file    range_kf.h
 * @brief   Obstacle range/closing-rate filter and time-to-collision estimate.
 *
 * State x = [distance_m, closing_rate_mps]. Distance shrinks at the closing
 * rate (constant-velocity target model with acceleration process noise).
 * Ultrasonic and infrared measurements are folded in as scalar updates with
 * their own noise, so a sensor drop-out simply means one fewer correction.
 * Time-to-collision is distance / closing_rate, guarded for the opening case.
 */
#ifndef RAS_RANGE_KF_H
#define RAS_RANGE_KF_H

#include "fusion/kalman.h"
#include "ras_types.h"

typedef struct {
    kf_t          kf;               /**< 2 states, 1 measurement. */
    ras_time_ms_t last_meas_ms;
    ras_time_ms_t last_predict_ms;
    bool          initialised;
    bool          object_present;
} range_kf_t;

void range_kf_init(range_kf_t *rng);

/** Time update; call at the ranging task rate. */
void range_kf_predict(range_kf_t *rng, ras_time_ms_t now_ms);

/** Fold in one distance measurement (ultrasonic or infrared). */
bool range_kf_update(range_kf_t *rng, const ras_range_meas_t *meas);

/** Produce the fused obstacle estimate, including TTC. */
void range_kf_get(const range_kf_t *rng, ras_obstacle_t *out,
                  ras_time_ms_t now_ms);

#endif /* RAS_RANGE_KF_H */
