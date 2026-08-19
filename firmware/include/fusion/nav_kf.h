/**
 * @file    nav_kf.h
 * @brief   Constant-acceleration navigation filter in a local tangent plane.
 *
 * State x = [north, east, vel_n, vel_e] in metres and m/s, referenced to the
 * first valid GPS fix (the tangent-plane origin). The IMU supplies horizontal
 * acceleration as a control input at the prediction rate; GPS supplies
 * position and velocity measurements whenever a fix is available. When the fix
 * goes stale the filter dead-reckons on the IMU alone and inflates its own
 * covariance so downstream code can see the growing uncertainty.
 */
#ifndef RAS_NAV_KF_H
#define RAS_NAV_KF_H

#include "fusion/kalman.h"
#include "ras_types.h"

typedef struct {
    kf_t          kf;               /**< 4 states, up to 4 measurements. */
    double        origin_lat;       /**< Tangent-plane origin, deg.       */
    double        origin_lon;
    float         meters_per_deg_lat;
    float         meters_per_deg_lon;
    bool          origin_set;
    ras_time_ms_t last_gps_ms;
    ras_time_ms_t last_predict_ms;
    bool          have_fix;
} nav_kf_t;

void nav_kf_init(nav_kf_t *nav);

/**
 * @brief Prediction step driven by body-frame horizontal acceleration.
 * @param accel_n  north acceleration, m/s^2 (already rotated to the plane)
 * @param accel_e  east acceleration,  m/s^2
 * @param now_ms   current time; dt is derived internally
 */
void nav_kf_predict(nav_kf_t *nav, float accel_n, float accel_e,
                    ras_time_ms_t now_ms);

/**
 * @brief Fold in a GPS fix. The first valid fix sets the tangent-plane origin.
 * @return true if the measurement was accepted (not gated as an outlier).
 */
bool nav_kf_update_gps(nav_kf_t *nav, const ras_gps_fix_t *fix);

/** Populate the public navigation state from the filter. */
void nav_kf_get_state(const nav_kf_t *nav, ras_nav_state_t *out,
                      ras_time_ms_t now_ms);

/** Convert a lat/lon to plane coordinates relative to the current origin. */
void nav_kf_project(const nav_kf_t *nav, double lat, double lon,
                    float *north_m, float *east_m);

#endif /* RAS_NAV_KF_H */
