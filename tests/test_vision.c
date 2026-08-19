/* Unit tests for the vision co-processor frame parser and the ADAS detectors
 * (forward vehicle, lane departure, crosswalk, pedestrian). */
#include "app/hazard_fsm.h"
#include "drivers/vision.h"
#include "ras_config.h"
#include "util/crc.h"
#include "test_framework.h"

#include <string.h>

TF_INIT();

/* Build a framed message with a correct CRC and push it through the parser. */
static bool feed_frame(vision_t *v, uint8_t type, const uint8_t *payload,
                       uint8_t len, uint32_t now)
{
    uint8_t frame[128];
    uint8_t n = 0u;
    frame[n++] = VISION_SYNC0;
    frame[n++] = VISION_SYNC1;
    frame[n++] = type;
    frame[n++] = len;
    for (uint8_t i = 0u; i < len; i++) { frame[n++] = payload[i]; }

    uint16_t crc = crc16_ccitt_update(CRC16_CCITT_INIT, type);
    crc = crc16_ccitt_update(crc, len);
    for (uint8_t i = 0u; i < len; i++) { crc = crc16_ccitt_update(crc, payload[i]); }
    frame[n++] = (uint8_t)(crc & 0xFFu);
    frame[n++] = (uint8_t)(crc >> 8);

    bool got = false;
    for (uint8_t i = 0u; i < n; i++) { got |= vision_push(v, frame[i], now); }
    return got;
}

static void put_i16(uint8_t *p, uint8_t *i, int16_t v)
{
    p[(*i)++] = (uint8_t)((uint16_t)v & 0xFFu);
    p[(*i)++] = (uint8_t)((uint16_t)v >> 8);
}
static void put_u16(uint8_t *p, uint8_t *i, uint16_t v)
{
    p[(*i)++] = (uint8_t)(v & 0xFFu);
    p[(*i)++] = (uint8_t)(v >> 8);
}

static void test_frame_crc_and_resync(void)
{
    vision_t v; vision_init(&v);
    uint8_t pl[8]; uint8_t i = 0u;
    put_u16(pl, &i, 1u);              /* present */
    /* crosswalk payload: present(u8), dist(u16), conf(u8) */
    uint8_t cw[4]; uint8_t j = 0u;
    cw[j++] = 1u; put_u16(cw, &j, 500u); cw[j++] = 90u;
    CHECK(feed_frame(&v, VISION_MSG_CROSSWALK, cw, j, 100u));
    CHECK(v.frames_ok == 1u);
    CHECK(v.frames_bad == 0u);

    /* Corrupt CRC: flip a payload byte after building -> parser must reject. */
    uint8_t bad[16]; uint8_t n = 0u;
    bad[n++] = VISION_SYNC0; bad[n++] = VISION_SYNC1;
    bad[n++] = VISION_MSG_CROSSWALK; bad[n++] = 4u;
    bad[n++] = 1u; bad[n++] = 0xF4u; bad[n++] = 0x01u; bad[n++] = 90u;
    bad[n++] = 0x00u; bad[n++] = 0x00u;   /* wrong crc */
    bool got = false;
    for (uint8_t k = 0u; k < n; k++) { got |= vision_push(&v, bad[k], 120u); }
    CHECK(!got);
    CHECK(v.frames_bad == 1u);
}

static void test_lane_decode(void)
{
    vision_t v; vision_init(&v);
    uint8_t pl[16]; uint8_t i = 0u;
    put_i16(pl, &i, 900);    /* left  0.900 m */
    put_i16(pl, &i, 1100);   /* right 1.100 m */
    put_i16(pl, &i, 600);    /* center +0.600 m (drifting right) */
    put_i16(pl, &i, 150);    /* heading err 0.150 rad */
    put_i16(pl, &i, 0);      /* curvature */
    pl[i++] = 2u;            /* departure = right */
    pl[i++] = 80u;          /* confidence */
    pl[i++] = 1u;           /* valid */
    CHECK(feed_frame(&v, VISION_MSG_LANES, pl, i, 200u));
    ras_vision_t out; vision_get(&v, &out, 200u);
    CHECK(out.valid);
    CHECK(out.lane.valid);
    CHECK_NEAR(out.lane.center_offset_m, 0.600f, 1e-3f);
    CHECK(out.lane.departure == RAS_LANE_DEPART_RIGHT);
}

static void test_vehicle_decode_and_nearest(void)
{
    vision_t v; vision_init(&v);
    uint8_t pl[64]; uint8_t i = 0u;
    pl[i++] = 2u;   /* two vehicles */
    /* veh 0: off-path, far */
    pl[i++] = 1u; put_i16(pl, &i, 300); put_u16(pl, &i, 1500);
    put_i16(pl, &i, 100); put_i16(pl, &i, 250); pl[i++] = 90u; pl[i++] = 0u;
    /* veh 1: in-path, 4.00 m, closing 3 m/s */
    pl[i++] = 2u; put_i16(pl, &i, 0); put_u16(pl, &i, 400);
    put_i16(pl, &i, 300); put_i16(pl, &i, 0); pl[i++] = 85u; pl[i++] = 1u;
    CHECK(feed_frame(&v, VISION_MSG_VEHICLES, pl, i, 300u));

    ras_vision_t out; vision_get(&v, &out, 300u);
    CHECK(out.vehicle_count == 2u);
    const ras_vehicle_t *nearest = vision_nearest_in_path(&out);
    CHECK(nearest != NULL);
    CHECK_NEAR(nearest->distance_m, 4.0f, 1e-2f);
    CHECK_NEAR(nearest->ttc_s, 4.0f / 3.0f, 0.05f);
}

static void test_stale_invalidates(void)
{
    vision_t v; vision_init(&v);
    uint8_t cw[4]; uint8_t j = 0u; cw[j++] = 1u; put_u16(cw, &j, 300u); cw[j++] = 90u;
    feed_frame(&v, VISION_MSG_CROSSWALK, cw, j, 1000u);
    ras_vision_t out;
    vision_get(&v, &out, 1100u); CHECK(out.valid);
    vision_get(&v, &out, 1500u); CHECK(!out.valid);   /* > RAS_VISION_STALE_MS */
}

/* ---- Detector tests over hand-built snapshots ----------------------- */
static ras_perception_t vis_snapshot(void)
{
    ras_perception_t p; memset(&p, 0, sizeof(p));
    p.imu.valid = true; p.imu.az = 9.80665f;
    p.attitude.valid = true;
    p.speed_mps = 10.0f;
    p.sensors_ok = true;
    p.obstacle.ttc_s = 1e30f;
    p.vision.valid = true;
    return p;
}

static void test_detect_fwd_vehicle(void)
{
    ras_perception_t p = vis_snapshot();
    p.vision.vehicle_count = 1u;
    p.vision.vehicles[0] = (ras_vehicle_t){ .in_path = true, .confidence = 90u,
        .distance_m = 2.0f, .closing_rate_mps = 3.0f, .ttc_s = 0.66f };
    ras_detection_t d = hz_detect_fwd_vehicle(&p);
    CHECK(d.active); CHECK(d.severity == RAS_SEV_CRITICAL);
}

static void test_detect_lane_departure(void)
{
    ras_perception_t p = vis_snapshot();
    p.vision.lane.valid = true; p.vision.lane.confidence = 80u;
    p.vision.lane.center_offset_m = 0.9f;
    p.vision.lane.departure = RAS_LANE_DEPART_RIGHT;
    ras_detection_t d = hz_detect_lane_departure(&p);
    CHECK(d.active); CHECK(d.severity == RAS_SEV_WARNING);

    p.speed_mps = 1.0f;   /* below LDW min speed -> suppressed */
    d = hz_detect_lane_departure(&p);
    CHECK(!d.active);
}

static void test_detect_pedestrian(void)
{
    ras_perception_t p = vis_snapshot();
    p.vision.pedestrian.present = true; p.vision.pedestrian.count = 1u;
    p.vision.pedestrian.confidence = 80u;
    p.vision.pedestrian.in_path = true;
    p.vision.pedestrian.nearest_distance_m = 3.0f;
    ras_detection_t d = hz_detect_pedestrian(&p);
    CHECK(d.active); CHECK(d.severity == RAS_SEV_CRITICAL);
}

static void test_detect_crosswalk(void)
{
    ras_perception_t p = vis_snapshot();
    p.vision.crosswalk.present = true; p.vision.crosswalk.confidence = 80u;
    p.vision.crosswalk.distance_m = 2.5f;
    ras_detection_t d = hz_detect_crosswalk(&p);
    CHECK(d.active); CHECK(d.severity == RAS_SEV_WARNING);
}

static void test_fsm_pedestrian_outranks_vehicle(void)
{
    hazard_fsm_t fsm; hazard_fsm_init(&fsm);
    ras_action_t act;
    ras_perception_t p = vis_snapshot();
    p.t_ms = 1000u;
    /* Pedestrian in path (critical) + a warning vehicle: pedestrian must win. */
    p.vision.pedestrian.present = true; p.vision.pedestrian.count = 1u;
    p.vision.pedestrian.confidence = 80u; p.vision.pedestrian.in_path = true;
    p.vision.pedestrian.nearest_distance_m = 3.0f;
    p.vision.vehicle_count = 1u;
    p.vision.vehicles[0] = (ras_vehicle_t){ .in_path = true, .confidence = 90u,
        .distance_m = 5.0f, .closing_rate_mps = 1.0f, .ttc_s = 5.0f };
    for (int i = 0; i < 4; i++) { p.t_ms += 20u; hazard_fsm_step(&fsm, &p, RAS_DT_CONTROL, &act); }
    CHECK(fsm.dominant == RAS_HZ_PEDESTRIAN);
    CHECK(fsm.mode == RAS_MODE_EMERGENCY);
    CHECK(act.emergency_brake);
}

static void test_fsm_lane_departure_steer_no_brake(void)
{
    hazard_fsm_t fsm; hazard_fsm_init(&fsm);
    ras_action_t act;
    ras_perception_t p = vis_snapshot();
    p.t_ms = 1000u;
    p.vision.lane.valid = true; p.vision.lane.confidence = 80u;
    p.vision.lane.center_offset_m = 0.9f;   /* drifting right */
    p.vision.lane.departure = RAS_LANE_DEPART_RIGHT;
    for (int i = 0; i < 5; i++) { p.t_ms += 20u; hazard_fsm_step(&fsm, &p, RAS_DT_CONTROL, &act); }
    CHECK(fsm.det[RAS_HZ_LANE_DEPARTURE].active);
    CHECK(!act.emergency_brake);            /* never brakes for LDW */
    CHECK(act.steer_assist < 0.0f);         /* nudge left, opposing the drift */
}

int main(void)
{
    printf("test_vision:\n");
    RUN_TEST(test_frame_crc_and_resync);
    RUN_TEST(test_lane_decode);
    RUN_TEST(test_vehicle_decode_and_nearest);
    RUN_TEST(test_stale_invalidates);
    RUN_TEST(test_detect_fwd_vehicle);
    RUN_TEST(test_detect_lane_departure);
    RUN_TEST(test_detect_pedestrian);
    RUN_TEST(test_detect_crosswalk);
    RUN_TEST(test_fsm_pedestrian_outranks_vehicle);
    RUN_TEST(test_fsm_lane_departure_steer_no_brake);
    TF_SUMMARY();
}
