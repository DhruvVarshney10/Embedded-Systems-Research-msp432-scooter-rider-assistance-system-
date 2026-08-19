/* Integration tests for attitude, navigation, and range fusion. */
#include "fusion/attitude_kf.h"
#include "fusion/nav_kf.h"
#include "fusion/range_kf.h"
#include "ras_config.h"
#include "util/mathutil.h"
#include "test_framework.h"

#include <math.h>
#include <string.h>

TF_INIT();

static ras_imu_sample_t level_sample(uint32_t t)
{
    ras_imu_sample_t s; memset(&s, 0, sizeof(s));
    s.az = 9.80665f;     /* 1 g on the down axis, level */
    s.valid = true; s.t_ms = t;
    return s;
}

static void test_attitude_levels_out(void)
{
    attitude_kf_t att; attitude_kf_init(&att);
    ras_attitude_t out;
    for (uint32_t i = 0; i < 400; i++) {
        ras_imu_sample_t s = level_sample(i * 5u);
        attitude_kf_step(&att, &s, 0.005f, &out);
    }
    CHECK(out.valid);
    CHECK_NEAR(out.roll, 0.0f, 0.02f);
    CHECK_NEAR(out.pitch, 0.0f, 0.02f);
}

static void test_attitude_estimates_roll(void)
{
    attitude_kf_t att; attitude_kf_init(&att);
    ras_attitude_t out;
    /* Tilt right by 30 deg: gravity now has a +y (right) component in body,
     * so ay should be -g*sin(roll) with the firmware frame. */
    const float roll = 30.0f * RAS_DEG2RAD;
    for (uint32_t i = 0; i < 600; i++) {
        ras_imu_sample_t s = level_sample(i * 5u);
        s.ay = 9.80665f * sinf(roll);
        s.az =  9.80665f * cosf(roll);
        attitude_kf_step(&att, &s, 0.005f, &out);
    }
    CHECK_NEAR(out.roll, roll, 0.05f);
}

static void test_gravity_removal(void)
{
    ras_attitude_t att; memset(&att, 0, sizeof(att));
    att.roll = 0.0f; att.pitch = 0.0f;
    float lon, lat, vert;
    /* Level, pure 1 g down plus 2 m/s^2 forward. */
    attitude_remove_gravity(&att, 2.0f, 0.0f, 9.80665f, &lon, &lat, &vert);
    CHECK_NEAR(lon, 2.0f, 1e-3f);
    CHECK_NEAR(lat, 0.0f, 1e-3f);
    CHECK_NEAR(vert, 0.0f, 1e-3f);
}

static void test_nav_tracks_gps(void)
{
    nav_kf_t nav; nav_kf_init(&nav);
    ras_gps_fix_t fix; memset(&fix, 0, sizeof(fix));
    fix.fix_valid = true; fix.sats = 8; fix.hdop = 1.0f;
    fix.lat_deg = 12.9716; fix.lon_deg = 77.5946;
    fix.speed_mps = 0.0f; fix.course_deg = 90.0f;

    for (uint32_t i = 0; i < 20; i++) {
        fix.t_ms = i * 100u;
        nav_kf_predict(&nav, 0.0f, 0.0f, fix.t_ms);
        nav_kf_update_gps(&nav, &fix);
    }
    ras_nav_state_t st;
    nav_kf_get_state(&nav, &st, 2000u);
    CHECK(st.valid);
    CHECK_NEAR(st.north_m, 0.0f, 1.0f);   /* sitting at the origin */
    CHECK_NEAR(st.east_m, 0.0f, 1.0f);
    CHECK(st.pos_sigma_m < 5.0f);
}

static void test_nav_dead_reckoning_flag(void)
{
    nav_kf_t nav; nav_kf_init(&nav);
    ras_gps_fix_t fix; memset(&fix, 0, sizeof(fix));
    fix.fix_valid = true; fix.sats = 8; fix.hdop = 1.0f;
    fix.lat_deg = 12.9716; fix.lon_deg = 77.5946;
    fix.t_ms = 0u;
    nav_kf_update_gps(&nav, &fix);

    ras_nav_state_t st;
    nav_kf_get_state(&nav, &st, 100u);
    CHECK(!st.dead_reckoning);
    nav_kf_get_state(&nav, &st, 5000u);   /* long past the GPS timeout */
    CHECK(st.dead_reckoning);
}

static void test_range_ttc(void)
{
    range_kf_t rng; range_kf_init(&rng);
    /* Object approaching from 3 m at ~2 m/s: distance drops each step. */
    float dist = 3.0f;
    uint32_t t = 0u;
    for (uint32_t i = 0; i < 26u; i++) {
        t = i * 50u;                      /* 20 Hz */
        range_kf_predict(&rng, t);
        ras_range_meas_t m = { dist, RAS_RANGE_R_ULTRASONIC, true, t };
        range_kf_update(&rng, &m);
        dist -= 0.1f;                     /* 2 m/s * 0.05 s */
    }
    ras_obstacle_t obs;
    range_kf_get(&rng, &obs, t);
    CHECK(obs.object_present);
    CHECK(obs.closing_rate_mps > 1.0f);   /* detected the approach */
    CHECK(obs.ttc_s < 5.0f);
}

int main(void)
{
    printf("test_fusion:\n");
    RUN_TEST(test_attitude_levels_out);
    RUN_TEST(test_attitude_estimates_roll);
    RUN_TEST(test_gravity_removal);
    RUN_TEST(test_nav_tracks_gps);
    RUN_TEST(test_nav_dead_reckoning_flag);
    RUN_TEST(test_range_ttc);
    TF_SUMMARY();
}
