#include "fusion/range_kf.h"
#include "fusion/matrix.h"
#include "ras_config.h"
#include "util/mathutil.h"

#include <math.h>
#include <stddef.h>

/* 1 dof gate, p = 0.997 -> 9.0. Rejects a single wild echo without dropping
 * a genuine fast-approaching object (which moves the mean smoothly). */
#define RANGE_NIS_GATE 9.0f

void range_kf_init(range_kf_t *rng)
{
    (void)kf_init(&rng->kf, 2u, 1u);

    float p0[4] = { RAS_RANGE_MAX_M * RAS_RANGE_MAX_M, 0.0f,
                    0.0f,                              4.0f };
    kf_set_covariance(&rng->kf, p0);

    const float h[2] = { 1.0f, 0.0f };   /* we measure distance only */
    kf_set_measurement(&rng->kf, h);

    rng->kf.x[0]          = RAS_RANGE_MAX_M;
    rng->kf.x[1]          = 0.0f;
    rng->last_meas_ms     = 0u;
    rng->last_predict_ms  = 0u;
    rng->initialised      = false;
    rng->object_present   = false;
}

void range_kf_predict(range_kf_t *rng, ras_time_ms_t now_ms)
{
    float dt;
    if (rng->last_predict_ms == 0u) {
        dt = 1.0f / (float)RAS_TASK_RANGE_HZ;
    } else {
        dt = (float)ras_elapsed(now_ms, rng->last_predict_ms) * 0.001f;
    }
    rng->last_predict_ms = now_ms;
    if (dt <= 0.0f) {
        return;
    }
    if (dt > 0.25f) {
        dt = 0.25f;
    }

    /* distance_{k} = distance - closing_rate * dt (closing_rate > 0 approaches). */
    const float f[4] = { 1.0f, -dt,
                         0.0f,  1.0f };
    kf_set_transition(&rng->kf, f);

    const float sa2 = RAS_RANGE_Q_ACCEL * RAS_RANGE_Q_ACCEL;
    const float dt2 = dt * dt;
    const float dt3 = dt2 * dt;
    const float dt4 = dt2 * dt2;
    const float q[4] = { 0.25f * dt4 * sa2, 0.5f * dt3 * sa2,
                         0.5f  * dt3 * sa2, dt2 * sa2 };
    kf_set_process_noise(&rng->kf, q);

    kf_predict(&rng->kf, NULL);

    /* Distance is physically bounded; keep the state inside the sensor range. */
    rng->kf.x[0] = ras_clampf(rng->kf.x[0], 0.0f, RAS_RANGE_MAX_M);
}

bool range_kf_update(range_kf_t *rng, const ras_range_meas_t *meas)
{
    if (!meas->valid) {
        return false;
    }
    if (meas->distance_m < RAS_RANGE_MIN_M || meas->distance_m > RAS_RANGE_MAX_M) {
        return false;                        /* out of the sensor's honest band */
    }

    if (!rng->initialised) {
        rng->kf.x[0]     = meas->distance_m; /* snap to the first real echo */
        rng->kf.x[1]     = 0.0f;
        rng->initialised = true;
    }

    const float r  = meas->sigma_m * meas->sigma_m;
    const bool  ok = kf_update_scalar(&rng->kf, 0u, meas->distance_m, r,
                                      RANGE_NIS_GATE);
    if (ok) {
        rng->last_meas_ms   = meas->t_ms;
        rng->object_present = (rng->kf.x[0] < (RAS_RANGE_MAX_M - 0.1f));
    }
    return ok;
}

void range_kf_get(const range_kf_t *rng, ras_obstacle_t *out,
                  ras_time_ms_t now_ms)
{
    const uint32_t age = ras_elapsed(now_ms, rng->last_meas_ms);
    const bool     stale = (rng->last_meas_ms == 0u) || (age > RAS_RANGE_STALE_MS);

    out->distance_m       = rng->kf.x[0];
    out->closing_rate_mps = rng->kf.x[1];
    out->object_present   = rng->object_present && !stale;
    out->valid            = rng->initialised && !stale;
    out->t_ms             = now_ms;

    if (out->closing_rate_mps > RAS_OBST_MIN_CLOSING && out->object_present) {
        out->ttc_s = out->distance_m / out->closing_rate_mps;
    } else {
        out->ttc_s = RAS_INF_F;              /* opening or static: no collision */
    }
}
