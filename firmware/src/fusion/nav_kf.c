#include "fusion/nav_kf.h"
#include "fusion/matrix.h"
#include "ras_config.h"
#include "util/mathutil.h"

#include <math.h>

/* Chi-square gate at 2 dof, p = 0.999 -> 13.8. A GPS jump larger than this
 * (multipath, urban canyon) is rejected and the filter keeps dead-reckoning. */
#define NAV_POS_NIS_GATE 13.8f

static void rebuild_transition(nav_kf_t *nav, float dt)
{
    /* x_k = F x_{k-1} + B u,  F is constant-velocity, B integrates accel. */
    float f[16];
    mat_identity(f, 4u);
    f[MAT_IDX(4, 0, 2)] = dt;      /* north += vel_n * dt */
    f[MAT_IDX(4, 1, 3)] = dt;      /* east  += vel_e * dt */
    kf_set_transition(&nav->kf, f);

    mat_zero(nav->kf.B, 4u, 4u);
    nav->kf.B[MAT_IDX(4, 0, 0)] = 0.5f * dt * dt;
    nav->kf.B[MAT_IDX(4, 1, 1)] = 0.5f * dt * dt;
    nav->kf.B[MAT_IDX(4, 2, 0)] = dt;
    nav->kf.B[MAT_IDX(4, 3, 1)] = dt;

    /* Process noise from a white-acceleration model, Q = G G' * sigma_a^2. */
    const float sa2 = RAS_NAV_Q_ACCEL * RAS_NAV_Q_ACCEL;
    const float dt2 = dt * dt;
    const float dt3 = dt2 * dt;
    const float dt4 = dt2 * dt2;
    float q[16];
    mat_zero(q, 4u, 4u);
    q[MAT_IDX(4, 0, 0)] = 0.25f * dt4 * sa2;
    q[MAT_IDX(4, 1, 1)] = 0.25f * dt4 * sa2;
    q[MAT_IDX(4, 0, 2)] = 0.5f  * dt3 * sa2;
    q[MAT_IDX(4, 2, 0)] = 0.5f  * dt3 * sa2;
    q[MAT_IDX(4, 1, 3)] = 0.5f  * dt3 * sa2;
    q[MAT_IDX(4, 3, 1)] = 0.5f  * dt3 * sa2;
    q[MAT_IDX(4, 2, 2)] = dt2 * sa2;
    q[MAT_IDX(4, 3, 3)] = dt2 * sa2;
    kf_set_process_noise(&nav->kf, q);
}

void nav_kf_init(nav_kf_t *nav)
{
    (void)kf_init(&nav->kf, 4u, 4u);

    float p0[16];
    mat_identity(p0, 4u);
    p0[MAT_IDX(4, 0, 0)] = 25.0f;  /* 5 m position sigma before first fix */
    p0[MAT_IDX(4, 1, 1)] = 25.0f;
    p0[MAT_IDX(4, 2, 2)] = 4.0f;   /* 2 m/s velocity sigma */
    p0[MAT_IDX(4, 3, 3)] = 4.0f;
    kf_set_covariance(&nav->kf, p0);

    /* Full measurement model: GPS observes all four states (pos + vel). */
    float h[16];
    mat_identity(h, 4u);
    kf_set_measurement(&nav->kf, h);

    nav->origin_lat        = 0.0;
    nav->origin_lon        = 0.0;
    nav->meters_per_deg_lat = 111320.0f;
    nav->meters_per_deg_lon = 111320.0f;
    nav->origin_set        = false;
    nav->have_fix          = false;
    nav->last_gps_ms       = 0u;
    nav->last_predict_ms   = 0u;
}

void nav_kf_project(const nav_kf_t *nav, double lat, double lon,
                    float *north_m, float *east_m)
{
    *north_m = (float)((lat - nav->origin_lat) * (double)nav->meters_per_deg_lat);
    *east_m  = (float)((lon - nav->origin_lon) * (double)nav->meters_per_deg_lon);
}

void nav_kf_predict(nav_kf_t *nav, float accel_n, float accel_e,
                    ras_time_ms_t now_ms)
{
    float dt;
    if (nav->last_predict_ms == 0u) {
        dt = RAS_DT_NAV;
    } else {
        dt = (float)ras_elapsed(now_ms, nav->last_predict_ms) * 0.001f;
    }
    nav->last_predict_ms = now_ms;

    if (dt <= 0.0f) {
        return;
    }
    if (dt > 0.5f) {
        dt = 0.5f;
    }

    rebuild_transition(nav, dt);
    const float u[4] = { accel_n, accel_e, 0.0f, 0.0f };
    kf_predict(&nav->kf, u);
}

bool nav_kf_update_gps(nav_kf_t *nav, const ras_gps_fix_t *fix)
{
    if (!fix->fix_valid || fix->sats < RAS_NAV_MIN_SATS) {
        return false;
    }

    if (!nav->origin_set) {
        nav->origin_lat = fix->lat_deg;
        nav->origin_lon = fix->lon_deg;
        /* Longitude metres-per-degree shrinks with latitude. */
        nav->meters_per_deg_lon =
            111320.0f * cosf((float)fix->lat_deg * RAS_DEG2RAD);
        nav->origin_set = true;

        float n, e;
        nav_kf_project(nav, fix->lat_deg, fix->lon_deg, &n, &e);
        nav->kf.x[0] = n;
        nav->kf.x[1] = e;
        nav->kf.x[2] = fix->speed_mps * cosf(fix->course_deg * RAS_DEG2RAD);
        nav->kf.x[3] = fix->speed_mps * sinf(fix->course_deg * RAS_DEG2RAD);
    }

    float n, e;
    nav_kf_project(nav, fix->lat_deg, fix->lon_deg, &n, &e);
    const float vn = fix->speed_mps * cosf(fix->course_deg * RAS_DEG2RAD);
    const float ve = fix->speed_mps * sinf(fix->course_deg * RAS_DEG2RAD);

    /* Scale measurement noise by HDOP: a poor geometry widens the ellipse. */
    const float hdop  = ras_maxf(fix->hdop, 1.0f);
    const float pos_s = RAS_NAV_R_POS_BASE * (1.0f + RAS_NAV_HDOP_SCALE * (hdop - 1.0f));
    const float vel_s = RAS_NAV_R_VEL_BASE * (1.0f + RAS_NAV_HDOP_SCALE * (hdop - 1.0f));

    float r[16];
    mat_zero(r, 4u, 4u);
    r[MAT_IDX(4, 0, 0)] = pos_s * pos_s;
    r[MAT_IDX(4, 1, 1)] = pos_s * pos_s;
    r[MAT_IDX(4, 2, 2)] = vel_s * vel_s;
    r[MAT_IDX(4, 3, 3)] = vel_s * vel_s;
    kf_set_measurement_noise(&nav->kf, r);

    const float z[4] = { n, e, vn, ve };
    const bool ok = kf_update(&nav->kf, z, NAV_POS_NIS_GATE);
    if (ok) {
        nav->have_fix    = true;
        nav->last_gps_ms = fix->t_ms;
    }
    return ok;
}

void nav_kf_get_state(const nav_kf_t *nav, ras_nav_state_t *out,
                      ras_time_ms_t now_ms)
{
    out->north_m = nav->kf.x[0];
    out->east_m  = nav->kf.x[1];
    out->vel_n   = nav->kf.x[2];
    out->vel_e   = nav->kf.x[3];
    out->speed_mps   = sqrtf(out->vel_n * out->vel_n + out->vel_e * out->vel_e);
    out->heading_rad = atan2f(out->vel_e, out->vel_n);
    out->pos_sigma_m = sqrtf(ras_maxf(nav->kf.P[MAT_IDX(4, 0, 0)],
                                      nav->kf.P[MAT_IDX(4, 1, 1)]));

    const uint32_t age = ras_elapsed(now_ms, nav->last_gps_ms);
    out->dead_reckoning = nav->have_fix && (age > RAS_NAV_GPS_TIMEOUT_MS);
    out->valid          = nav->origin_set;
    out->t_ms           = now_ms;
}
