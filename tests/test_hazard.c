/* Unit tests for the hazard detectors and the FSM arbitration/latching. */
#include "app/hazard_fsm.h"
#include "ras_config.h"
#include "test_framework.h"

#include <string.h>

TF_INIT();

static ras_perception_t base_snapshot(uint32_t t_ms)
{
    ras_perception_t p;
    memset(&p, 0, sizeof(p));
    p.attitude.valid = true;
    p.imu.valid      = true;
    p.imu.az         = 9.80665f;    /* 1 g down at rest */
    p.speed_mps      = 8.0f;
    p.sensors_ok     = true;
    p.obstacle.ttc_s = 1e30f;
    p.battery_v      = 12.0f;
    p.t_ms           = t_ms;
    return p;
}

static void test_detect_sharp_turn(void)
{
    ras_perception_t p = base_snapshot(0);
    p.attitude.yaw_rate = 1.5f;      /* above critical */
    ras_detection_t d = hz_detect_sharp_turn(&p);
    CHECK(d.active);
    CHECK(d.severity == RAS_SEV_CRITICAL);

    p.speed_mps = 0.5f;              /* too slow to matter */
    d = hz_detect_sharp_turn(&p);
    CHECK(!d.active);
}

static void test_detect_hard_stop(void)
{
    ras_perception_t p = base_snapshot(0);
    p.long_accel = -6.0f;            /* strong deceleration */
    ras_detection_t d = hz_detect_hard_stop(&p);
    CHECK(d.active);
    CHECK(d.severity == RAS_SEV_CRITICAL);
}

static void test_detect_obstacle_ttc(void)
{
    ras_perception_t p = base_snapshot(0);
    p.obstacle.valid          = true;
    p.obstacle.object_present = true;
    p.obstacle.distance_m     = 2.0f;
    p.obstacle.ttc_s          = 0.5f;   /* critical by time-to-collision */
    ras_detection_t d = hz_detect_obstacle(&p);
    CHECK(d.active);
    CHECK(d.severity == RAS_SEV_CRITICAL);
}

static void test_detect_road_impact(void)
{
    ras_perception_t p = base_snapshot(0);
    p.vert_accel = 15.0f;            /* big vertical excursion */
    ras_detection_t d = hz_detect_road_impact(&p);
    CHECK(d.active);
    CHECK(d.severity == RAS_SEV_CRITICAL);
}

/* Drive the FSM for N cycles at 50 Hz with a fixed snapshot mutator. */
static void run_cycles(hazard_fsm_t *fsm, ras_perception_t *p,
                       ras_action_t *act, uint32_t n)
{
    for (uint32_t i = 0; i < n; i++) {
        p->t_ms += 20u;             /* 50 Hz */
        hazard_fsm_step(fsm, p, RAS_DT_CONTROL, act);
    }
}

static void test_fsm_emergency_brake_on_obstacle(void)
{
    hazard_fsm_t fsm; hazard_fsm_init(&fsm);
    ras_action_t act;
    ras_perception_t p = base_snapshot(1000);
    p.obstacle.valid = true; p.obstacle.object_present = true;
    p.obstacle.distance_m = 0.3f;   /* inside critical distance */

    run_cycles(&fsm, &p, &act, 5);
    CHECK(fsm.mode == RAS_MODE_EMERGENCY);
    CHECK(act.emergency_brake);
    CHECK(act.brake_demand >= RAS_BRAKE_EMERGENCY_DUTY - 0.01f);
    CHECK(act.throttle_limit <= 0.01f);
    CHECK(act.reroute_request);
}

static void test_fsm_debounce_ignores_single_spike(void)
{
    hazard_fsm_t fsm; hazard_fsm_init(&fsm);
    ras_action_t act;
    ras_perception_t p = base_snapshot(1000);

    /* One cycle of hard-stop then back to normal: should not latch WARNING. */
    p.long_accel = -6.0f;
    p.t_ms += 20u; hazard_fsm_step(&fsm, &p, RAS_DT_CONTROL, &act);
    p.long_accel = 0.0f;
    p.t_ms += 20u; hazard_fsm_step(&fsm, &p, RAS_DT_CONTROL, &act);
    CHECK(fsm.det[RAS_HZ_HARD_STOP].severity != RAS_SEV_CRITICAL);
}

static void test_fsm_priority_crash_wins(void)
{
    hazard_fsm_t fsm; hazard_fsm_init(&fsm);
    ras_action_t act;
    ras_perception_t p = base_snapshot(1000);
    /* Simultaneous sharp turn and a crash-magnitude spike. */
    p.attitude.yaw_rate = 1.5f;
    p.imu.ax = 25.0f; p.imu.ay = 20.0f; p.imu.az = 10.0f;   /* >30 g total */
    run_cycles(&fsm, &p, &act, 4);
    CHECK(fsm.dominant == RAS_HZ_CRASH);
    CHECK(fsm.mode == RAS_MODE_EMERGENCY);
}

static void test_fsm_sensor_fault_forces_fault_mode(void)
{
    hazard_fsm_t fsm; hazard_fsm_init(&fsm);
    ras_action_t act;
    ras_perception_t p = base_snapshot(1000);
    p.sensors_ok = false;
    run_cycles(&fsm, &p, &act, 3);
    CHECK(fsm.mode == RAS_MODE_FAULT);
    CHECK(act.cut_drive);
    CHECK(!act.emergency_brake);    /* fail-safe: no braking we can't trust */
    CHECK(act.alert == RAS_ALERT_FAULT);
}

static void test_fsm_latch_holds_then_clears(void)
{
    hazard_fsm_t fsm; hazard_fsm_init(&fsm);
    ras_action_t act;
    ras_perception_t p = base_snapshot(1000);

    /* Trigger a road impact (latches for RAS_IMPACT_LATCH_MS). */
    p.vert_accel = 15.0f;
    run_cycles(&fsm, &p, &act, 3);
    CHECK(fsm.det[RAS_HZ_ROAD_IMPACT].severity == RAS_SEV_CRITICAL);

    /* Remove the stimulus; the latch should hold well past min-dwell. */
    p.vert_accel = 0.0f;
    run_cycles(&fsm, &p, &act, 10);   /* 200 ms < 2000 ms latch */
    CHECK(fsm.det[RAS_HZ_ROAD_IMPACT].active);

    /* After the full latch window it clears. */
    run_cycles(&fsm, &p, &act, 110);  /* +2200 ms */
    CHECK(!fsm.det[RAS_HZ_ROAD_IMPACT].active);
}

int main(void)
{
    printf("test_hazard:\n");
    RUN_TEST(test_detect_sharp_turn);
    RUN_TEST(test_detect_hard_stop);
    RUN_TEST(test_detect_obstacle_ttc);
    RUN_TEST(test_detect_road_impact);
    RUN_TEST(test_fsm_emergency_brake_on_obstacle);
    RUN_TEST(test_fsm_debounce_ignores_single_spike);
    RUN_TEST(test_fsm_priority_crash_wins);
    RUN_TEST(test_fsm_sensor_fault_forces_fault_mode);
    RUN_TEST(test_fsm_latch_holds_then_clears);
    TF_SUMMARY();
}
