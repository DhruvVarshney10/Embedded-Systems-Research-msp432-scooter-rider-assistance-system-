#include "app/hazard_fsm.h"
#include "drivers/vision.h"
#include "ras_config.h"
#include "util/mathutil.h"

#include <math.h>
#include <stddef.h>

/* ------------------------------------------------------------------ */
/* Detectors                                                           */
/*                                                                     */
/* Each returns an instantaneous severity from the current snapshot;   */
/* debouncing and latching happen in the FSM, not here, so the         */
/* detectors stay pure functions and are trivially testable.           */
/* ------------------------------------------------------------------ */

ras_detection_t hz_detect_sharp_turn(const ras_perception_t *p)
{
    ras_detection_t d = { RAS_HZ_SHARP_TURN, RAS_SEV_NONE, 0.0f, false };

    /* A turn is only a hazard with forward speed; a parked handlebar twist
     * is not. */
    if (p->speed_mps < RAS_TURN_MIN_SPEED) {
        return d;
    }

    const float yaw = ras_absf(p->attitude.yaw_rate);
    const float lat = ras_absf(p->lat_accel);
    const float roll = ras_absf(p->attitude.roll);
    d.metric = ras_maxf(yaw, lat / RAS_G);   /* report the stronger cue */

    if (yaw >= RAS_TURN_YAWRATE_CRIT || lat >= RAS_TURN_LATACC_CRIT ||
        roll >= RAS_TURN_ROLL_CRIT) {
        d.severity = RAS_SEV_CRITICAL;
        d.active   = true;
    } else if (yaw >= RAS_TURN_YAWRATE_WARN || lat >= RAS_TURN_LATACC_WARN) {
        d.severity = RAS_SEV_WARNING;
        d.active   = true;
    }
    return d;
}

ras_detection_t hz_detect_hard_stop(const ras_perception_t *p)
{
    ras_detection_t d = { RAS_HZ_HARD_STOP, RAS_SEV_NONE, 0.0f, false };

    /* Longitudinal deceleration is negative longitudinal accel (x = forward). */
    const float decel = -p->long_accel;
    d.metric = decel;

    if (decel >= RAS_HARDSTOP_DECEL_CRIT) {
        d.severity = RAS_SEV_CRITICAL;
        d.active   = true;
    } else if (decel >= RAS_HARDSTOP_DECEL_WARN) {
        d.severity = RAS_SEV_WARNING;
        d.active   = true;
    }
    return d;
}

ras_detection_t hz_detect_road_impact(const ras_perception_t *p)
{
    ras_detection_t d = { RAS_HZ_ROAD_IMPACT, RAS_SEV_NONE, 0.0f, false };

    /* vert_accel is gravity-compensated; a smooth road sits near zero. Both
     * the excursion magnitude and the jerk have to be considered, because a
     * sharp pothole edge shows up in jerk before the peak. */
    const float excursion = ras_absf(p->vert_accel);
    const float jerk      = ras_absf(p->vert_jerk);
    d.metric = excursion;

    if (excursion >= RAS_IMPACT_VERT_CRIT || jerk >= RAS_IMPACT_JERK_CRIT) {
        d.severity = RAS_SEV_CRITICAL;
        d.active   = true;
    } else if (excursion >= RAS_IMPACT_VERT_WARN) {
        d.severity = RAS_SEV_WARNING;
        d.active   = true;
    }
    return d;
}

ras_detection_t hz_detect_obstacle(const ras_perception_t *p)
{
    ras_detection_t d = { RAS_HZ_OBSTACLE, RAS_SEV_NONE, 0.0f, false };

    if (!p->obstacle.valid || !p->obstacle.object_present) {
        return d;
    }

    const float dist = p->obstacle.distance_m;
    const float ttc  = p->obstacle.ttc_s;
    d.metric = dist;

    /* Distance and time-to-collision are OR-combined: a wall right in front
     * is critical even at zero closing speed, and a fast approach is critical
     * even while still a metre out. */
    if (dist <= RAS_OBST_DIST_CRIT || ttc <= RAS_OBST_TTC_CRIT) {
        d.severity = RAS_SEV_CRITICAL;
        d.active   = true;
    } else if (dist <= RAS_OBST_DIST_WARN || ttc <= RAS_OBST_TTC_WARN) {
        d.severity = RAS_SEV_WARNING;
        d.active   = true;
    }
    return d;
}

ras_detection_t hz_detect_crash(const ras_perception_t *p)
{
    ras_detection_t d = { RAS_HZ_CRASH, RAS_SEV_NONE, 0.0f, false };

    const float mag = sqrtf(p->imu.ax * p->imu.ax +
                            p->imu.ay * p->imu.ay +
                            p->imu.az * p->imu.az);
    d.metric = mag;

    /* A crash is an un-survivable total-acceleration spike or a lean past the
     * point of recovery -- both latch for a long time. */
    if (mag >= RAS_CRASH_ACC_MAG || ras_absf(p->attitude.roll) >= 1.30f) {
        d.severity = RAS_SEV_CRITICAL;
        d.active   = true;
    }
    return d;
}

/* ---- Forward vehicle collision (camera-fused) ------------------------ */
ras_detection_t hz_detect_fwd_vehicle(const ras_perception_t *p)
{
    ras_detection_t d = { RAS_HZ_FWD_VEHICLE, RAS_SEV_NONE, 0.0f, false };
    if (!p->vision.valid) {
        return d;
    }
    const ras_vehicle_t *v = vision_nearest_in_path(&p->vision);
    if (v == NULL) {
        return d;
    }
    d.metric = v->distance_m;

    /* Distance OR time-to-collision, same philosophy as the ranging obstacle
     * detector but on a longer horizon since the camera sees much further. */
    if (v->distance_m <= RAS_FCW_DIST_CRIT || v->ttc_s <= RAS_FCW_TTC_CRIT) {
        d.severity = RAS_SEV_CRITICAL;
        d.active   = true;
    } else if (v->distance_m <= RAS_FCW_DIST_WARN || v->ttc_s <= RAS_FCW_TTC_WARN) {
        d.severity = RAS_SEV_WARNING;
        d.active   = true;
    }
    return d;
}

/* ---- Lane departure -------------------------------------------------- */
ras_detection_t hz_detect_lane_departure(const ras_perception_t *p)
{
    ras_detection_t d = { RAS_HZ_LANE_DEPARTURE, RAS_SEV_NONE, 0.0f, false };
    const ras_lane_t *ln = &p->vision.lane;

    /* Only meaningful with a valid lane, decent confidence, and real speed;
     * lane keeping at walking pace would be a nuisance. */
    if (!p->vision.valid || !ln->valid ||
        ln->confidence < RAS_LDW_MIN_CONFIDENCE ||
        p->speed_mps < RAS_LDW_MIN_SPEED) {
        return d;
    }

    const float dev  = ras_absf(ln->center_offset_m);
    const float edge = ras_minf(ln->left_offset_m, ln->right_offset_m);
    d.metric = dev;

    /* Crossing a line, or a large centre deviation, is a warning; the system
     * never autonomously brakes for lane departure (a two-wheeler correction
     * is a steering nudge + alert), so this tops out at WARNING. */
    const bool crossing = (ln->departure != RAS_LANE_DEPART_NONE) ||
                          (edge <= RAS_LDW_EDGE_WARN);
    if (dev >= RAS_LDW_OFFSET_CRIT || crossing) {
        d.severity = RAS_SEV_WARNING;
        d.active   = true;
    } else if (dev >= RAS_LDW_OFFSET_WARN ||
               ras_absf(ln->heading_error_m) >= RAS_LDW_HEADING_WARN) {
        d.severity = RAS_SEV_ADVISORY;
        d.active   = true;
    }
    return d;
}

/* ---- Crosswalk / stop line ------------------------------------------- */
ras_detection_t hz_detect_crosswalk(const ras_perception_t *p)
{
    ras_detection_t d = { RAS_HZ_CROSSWALK, RAS_SEV_NONE, 0.0f, false };
    const ras_crosswalk_t *cw = &p->vision.crosswalk;

    if (!p->vision.valid || !cw->present ||
        cw->confidence < RAS_CROSSWALK_MIN_CONFIDENCE ||
        p->speed_mps < RAS_CROSSWALK_MIN_SPEED) {
        return d;
    }
    d.metric = cw->distance_m;

    if (cw->distance_m <= RAS_CROSSWALK_DIST_CRIT) {
        d.severity = RAS_SEV_WARNING;    /* close crosswalk: assisted slow-down */
        d.active   = true;
    } else if (cw->distance_m <= RAS_CROSSWALK_DIST_WARN) {
        d.severity = RAS_SEV_ADVISORY;   /* approach: caution + throttle cap    */
        d.active   = true;
    }
    return d;
}

/* ---- Pedestrian ------------------------------------------------------ */
ras_detection_t hz_detect_pedestrian(const ras_perception_t *p)
{
    ras_detection_t d = { RAS_HZ_PEDESTRIAN, RAS_SEV_NONE, 0.0f, false };
    const ras_pedestrian_t *pd = &p->vision.pedestrian;

    if (!p->vision.valid || !pd->present ||
        pd->confidence < RAS_PED_MIN_CONFIDENCE) {
        return d;
    }
    d.metric = pd->nearest_distance_m;

    /* A pedestrian in our path close ahead is the strongest vision hazard and
     * warrants autonomous braking; off-path or further out is a warning. */
    if (pd->in_path && pd->nearest_distance_m <= RAS_PED_DIST_CRIT) {
        d.severity = RAS_SEV_CRITICAL;
        d.active   = true;
    } else if (pd->nearest_distance_m <= RAS_PED_DIST_WARN) {
        d.severity = RAS_SEV_WARNING;
        d.active   = true;
    }
    return d;
}

/* ------------------------------------------------------------------ */
/* Debounce + latch                                                    */
/* ------------------------------------------------------------------ */

static ras_time_ms_t latch_duration(ras_hazard_id_t id)
{
    switch (id) {
    case RAS_HZ_ROAD_IMPACT: return RAS_IMPACT_LATCH_MS;
    case RAS_HZ_CRASH:       return RAS_CRASH_LATCH_MS;
    default:                 return 0u;
    }
}

static void detector_apply(detector_state_t *ds, ras_hazard_id_t id,
                           ras_severity_t raw, float metric, ras_time_ms_t now)
{
    ds->raw_severity = raw;
    ds->metric       = metric;

    /* Count consecutive cycles at each severity for debouncing. */
    if (raw >= RAS_SEV_CRITICAL) {
        ds->crit_count = (uint8_t)(ds->crit_count + 1u);
        ds->warn_count = (uint8_t)(ds->warn_count + 1u);
    } else if (raw >= RAS_SEV_WARNING) {
        ds->crit_count = 0u;
        ds->warn_count = (uint8_t)(ds->warn_count + 1u);
    } else {
        ds->crit_count = 0u;
        ds->warn_count = 0u;
    }

    ras_severity_t candidate = RAS_SEV_NONE;
    if (ds->crit_count >= RAS_DEBOUNCE_CRIT_CYCLES) {
        candidate = RAS_SEV_CRITICAL;
    } else if (ds->warn_count >= RAS_DEBOUNCE_WARN_CYCLES) {
        candidate = RAS_SEV_WARNING;
    }

    /* Escalation is immediate; de-escalation must respect min-dwell + latch. */
    if (candidate > ds->severity) {
        ds->severity       = candidate;
        ds->entered_ms     = now;
        ds->latch_until_ms = now + latch_duration(id);
    } else if (candidate < ds->severity) {
        const bool dwell_ok  = ras_elapsed(now, ds->entered_ms) >= RAS_HAZARD_MIN_DWELL_MS;
        const bool latch_ok  = (ds->latch_until_ms == 0u) ||
                               ((int32_t)(now - ds->latch_until_ms) >= 0);
        if (dwell_ok && latch_ok) {
            ds->severity   = candidate;
            ds->entered_ms = now;
        }
        /* else: hold the higher severity until the latch/dwell expires */
    }

    ds->active = (ds->severity != RAS_SEV_NONE);
}

/* ------------------------------------------------------------------ */
/* Arbitration                                                         */
/* ------------------------------------------------------------------ */

static ras_mode_t severity_to_mode(ras_severity_t sev)
{
    switch (sev) {
    case RAS_SEV_CRITICAL: return RAS_MODE_EMERGENCY;
    case RAS_SEV_WARNING:  return RAS_MODE_WARNING;
    case RAS_SEV_ADVISORY: return RAS_MODE_CAUTION;
    default:               return RAS_MODE_NOMINAL;
    }
}

/* Priority order for choosing which hazard "owns" the mode. */
static const ras_hazard_id_t k_priority[] = {
    RAS_HZ_CRASH,
    RAS_HZ_SENSOR_FAULT,
    RAS_HZ_PEDESTRIAN,      /* a person in the path outranks everything else */
    RAS_HZ_FWD_VEHICLE,
    RAS_HZ_OBSTACLE,
    RAS_HZ_CROSSWALK,
    RAS_HZ_ROAD_IMPACT,
    RAS_HZ_HARD_STOP,
    RAS_HZ_LANE_DEPARTURE,
    RAS_HZ_SHARP_TURN
};

/* ------------------------------------------------------------------ */
/* Closed-loop braking                                                 */
/* ------------------------------------------------------------------ */

static float brake_control(hazard_fsm_t *fsm, const ras_perception_t *p,
                           float decel_target, float dt)
{
    /* Measured deceleration is the negative of longitudinal accel. PI on the
     * error, clamped, with integral anti-windup. */
    const float measured_decel = -p->long_accel;
    const float error          = decel_target - measured_decel;

    fsm->brake_integral += error * dt;
    fsm->brake_integral  = ras_clampf(fsm->brake_integral,
                                      -RAS_BRAKE_I_LIMIT, RAS_BRAKE_I_LIMIT);

    float cmd = RAS_BRAKE_KP * error + RAS_BRAKE_KI * fsm->brake_integral;
    cmd = ras_clampf(cmd, 0.0f, 1.0f);
    return cmd;
}

/* ------------------------------------------------------------------ */
/* Public API                                                          */
/* ------------------------------------------------------------------ */

void hazard_fsm_init(hazard_fsm_t *fsm)
{
    fsm->mode      = RAS_MODE_INIT;
    fsm->prev_mode = RAS_MODE_INIT;
    for (uint8_t i = 0u; i < RAS_HZ_COUNT; i++) {
        fsm->det[i].severity       = RAS_SEV_NONE;
        fsm->det[i].raw_severity   = RAS_SEV_NONE;
        fsm->det[i].warn_count     = 0u;
        fsm->det[i].crit_count     = 0u;
        fsm->det[i].entered_ms     = 0u;
        fsm->det[i].latch_until_ms = 0u;
        fsm->det[i].metric         = 0.0f;
        fsm->det[i].active         = false;
    }
    fsm->active_mask        = 0u;
    fsm->dominant           = RAS_HZ_NONE;
    fsm->dominant_severity  = RAS_SEV_NONE;

    /* Road-impact high-pass isolates the transient from a slow slope. */
    hpf1_init(&fsm->vert_hpf, 2.0f, RAS_DT_CONTROL);
    fsm->prev_vert_accel   = 0.0f;
    fsm->prev_vert_valid   = false;
    fsm->recovery_until_ms = 0u;
    fsm->last_ms           = 0u;

    fsm->brake_integral    = 0.0f;
    slew_init(&fsm->brake_slew,    0.0f, RAS_BRAKE_SLEW_PER_S, RAS_DT_CONTROL);
    slew_init(&fsm->throttle_slew, 1.0f, RAS_MOTOR_SLEW_PER_S, RAS_DT_CONTROL);
    fsm->event_counter     = 0u;
}

void hazard_fsm_step(hazard_fsm_t *fsm, const ras_perception_t *p,
                     float dt, ras_action_t *out)
{
    const ras_time_ms_t now = p->t_ms;
    fsm->last_ms = now;

    /* ---- Run detectors --------------------------------------------- */
    const ras_detection_t turn   = hz_detect_sharp_turn(p);
    const ras_detection_t stop   = hz_detect_hard_stop(p);
    const ras_detection_t impact = hz_detect_road_impact(p);
    const ras_detection_t obst   = hz_detect_obstacle(p);
    const ras_detection_t fveh   = hz_detect_fwd_vehicle(p);
    const ras_detection_t lane   = hz_detect_lane_departure(p);
    const ras_detection_t cwalk  = hz_detect_crosswalk(p);
    const ras_detection_t ped    = hz_detect_pedestrian(p);
    const ras_detection_t crash  = hz_detect_crash(p);

    detector_apply(&fsm->det[RAS_HZ_SHARP_TURN], RAS_HZ_SHARP_TURN,
                   turn.severity, turn.metric, now);
    detector_apply(&fsm->det[RAS_HZ_HARD_STOP], RAS_HZ_HARD_STOP,
                   stop.severity, stop.metric, now);
    detector_apply(&fsm->det[RAS_HZ_ROAD_IMPACT], RAS_HZ_ROAD_IMPACT,
                   impact.severity, impact.metric, now);
    detector_apply(&fsm->det[RAS_HZ_OBSTACLE], RAS_HZ_OBSTACLE,
                   obst.severity, obst.metric, now);
    detector_apply(&fsm->det[RAS_HZ_FWD_VEHICLE], RAS_HZ_FWD_VEHICLE,
                   fveh.severity, fveh.metric, now);
    detector_apply(&fsm->det[RAS_HZ_LANE_DEPARTURE], RAS_HZ_LANE_DEPARTURE,
                   lane.severity, lane.metric, now);
    detector_apply(&fsm->det[RAS_HZ_CROSSWALK], RAS_HZ_CROSSWALK,
                   cwalk.severity, cwalk.metric, now);
    detector_apply(&fsm->det[RAS_HZ_PEDESTRIAN], RAS_HZ_PEDESTRIAN,
                   ped.severity, ped.metric, now);
    detector_apply(&fsm->det[RAS_HZ_CRASH], RAS_HZ_CRASH,
                   crash.severity, crash.metric, now);

    /* Sensor fault is asserted directly from the perception health flag. */
    detector_apply(&fsm->det[RAS_HZ_SENSOR_FAULT], RAS_HZ_SENSOR_FAULT,
                   p->sensors_ok ? RAS_SEV_NONE : RAS_SEV_CRITICAL,
                   0.0f, now);

    /* ---- Arbitrate ------------------------------------------------- */
    fsm->active_mask       = 0u;
    fsm->dominant          = RAS_HZ_NONE;
    fsm->dominant_severity = RAS_SEV_NONE;

    for (uint8_t i = 1u; i < RAS_HZ_COUNT; i++) {
        if (fsm->det[i].active) {
            fsm->active_mask |= RAS_HZ_BIT(i);
        }
    }
    for (uint8_t k = 0u; k < (uint8_t)(sizeof(k_priority) / sizeof(k_priority[0])); k++) {
        const ras_hazard_id_t id = k_priority[k];
        if (fsm->det[id].active &&
            fsm->det[id].severity > fsm->dominant_severity) {
            fsm->dominant          = id;
            fsm->dominant_severity = fsm->det[id].severity;
        }
    }

    /* ---- Resolve mode ---------------------------------------------- */
    ras_mode_t mode;
    if (fsm->det[RAS_HZ_SENSOR_FAULT].active) {
        mode = RAS_MODE_FAULT;
    } else {
        mode = severity_to_mode(fsm->dominant_severity);
        if (mode == RAS_MODE_NOMINAL &&
            ras_elapsed(now, fsm->recovery_until_ms) < RAS_RECOVERY_MS &&
            (int32_t)(now - fsm->recovery_until_ms) < 0) {
            mode = RAS_MODE_CAUTION;    /* stay cautious through cool-down */
        }
    }
    fsm->prev_mode = fsm->mode;
    fsm->mode      = mode;

    /* ---- Build action vector --------------------------------------- */
    ras_action_t act = {
        .throttle_limit  = 1.0f,
        .brake_demand    = 0.0f,
        .decel_target    = 0.0f,
        .emergency_brake = false,
        .cut_drive       = false,
        .reroute_request = false,
        .steer_assist    = 0.0f,
        .alert           = RAS_ALERT_OFF
    };

    switch (mode) {
    case RAS_MODE_INIT:
        act.throttle_limit = 0.0f;
        act.cut_drive      = true;
        act.alert          = RAS_ALERT_INFO;
        break;

    case RAS_MODE_NOMINAL:
        act.throttle_limit = 1.0f;
        act.alert          = RAS_ALERT_OFF;
        break;

    case RAS_MODE_CAUTION:
        act.throttle_limit = RAS_THROTTLE_LIMIT_CAUTION;
        act.alert          = RAS_ALERT_INFO;
        break;

    case RAS_MODE_WARNING:
        act.throttle_limit = RAS_THROTTLE_LIMIT_WARNING;
        act.decel_target   = RAS_BRAKE_DECEL_TARGET_WARN;
        act.brake_demand   = brake_control(fsm, p, act.decel_target, dt);
        act.alert          = RAS_ALERT_WARN;
        /* Anything blocking the path ahead should prompt a re-route. */
        if (fsm->dominant == RAS_HZ_OBSTACLE ||
            fsm->dominant == RAS_HZ_FWD_VEHICLE ||
            fsm->dominant == RAS_HZ_PEDESTRIAN ||
            fsm->dominant == RAS_HZ_CROSSWALK) {
            act.reroute_request = true;
        }
        break;

    case RAS_MODE_EMERGENCY:
        act.throttle_limit  = 0.0f;
        act.cut_drive       = true;
        act.emergency_brake = true;
        act.decel_target    = RAS_BRAKE_DECEL_TARGET_CRIT;
        /* Closed-loop demand, floored so we always command real braking. */
        act.brake_demand    = ras_maxf(brake_control(fsm, p, act.decel_target, dt),
                                       RAS_BRAKE_EMERGENCY_DUTY);
        act.alert           = RAS_ALERT_CRITICAL;
        if (fsm->dominant == RAS_HZ_OBSTACLE ||
            fsm->dominant == RAS_HZ_FWD_VEHICLE ||
            fsm->dominant == RAS_HZ_PEDESTRIAN) {
            act.reroute_request = true;
        }
        fsm->recovery_until_ms = now + RAS_RECOVERY_MS;
        break;

    case RAS_MODE_FAULT:
    default:
        /* Fail-safe: cut drive, no autonomous braking we cannot trust, alert. */
        act.throttle_limit  = 0.0f;
        act.cut_drive       = true;
        act.emergency_brake = false;
        act.alert           = RAS_ALERT_FAULT;
        break;
    }

    /* Lane-keeping advisory: a steer nudge proportional to the lateral
     * deviation, opposite the drift direction. This is advisory output for an
     * optional steering-assist actuator; the value is 0 with no lane hazard and
     * the system never brakes for lane departure. */
    if (fsm->det[RAS_HZ_LANE_DEPARTURE].active && p->vision.lane.valid) {
        const float nudge = -RAS_LDW_STEER_GAIN * p->vision.lane.center_offset_m;
        act.steer_assist = ras_clampf(nudge, -1.0f, 1.0f);
    }

    /* Reset the brake integrator whenever we are not actively braking, so it
     * cannot wind up between events. */
    if (act.brake_demand <= 0.0f) {
        fsm->brake_integral = 0.0f;
    }

    /* Rate-limit the actuator commands for mechanical smoothness, but never
     * slew-limit an emergency brake -- that must be immediate. */
    if (act.emergency_brake) {
        fsm->brake_slew.value = act.brake_demand;
    } else {
        act.brake_demand = slew_update(&fsm->brake_slew, act.brake_demand);
    }
    /* Cutting drive is a safety action: snap the throttle ceiling to its
     * target immediately rather than slewing it down. Only a rising throttle
     * limit (returning authority to the rider) is rate-limited for comfort. */
    if (act.cut_drive || act.throttle_limit <= fsm->throttle_slew.value) {
        fsm->throttle_slew.value = act.throttle_limit;
    } else {
        act.throttle_limit = slew_update(&fsm->throttle_slew, act.throttle_limit);
    }

    if (mode != fsm->prev_mode) {
        fsm->event_counter++;           /* a mode edge is a black-box event */
    }

    *out = act;
}

const char *ras_mode_name(ras_mode_t mode)
{
    switch (mode) {
    case RAS_MODE_INIT:      return "INIT";
    case RAS_MODE_NOMINAL:   return "NOMINAL";
    case RAS_MODE_CAUTION:   return "CAUTION";
    case RAS_MODE_WARNING:   return "WARNING";
    case RAS_MODE_EMERGENCY: return "EMERGENCY";
    case RAS_MODE_FAULT:     return "FAULT";
    default:                 return "?";
    }
}

const char *ras_hazard_name(ras_hazard_id_t id)
{
    switch (id) {
    case RAS_HZ_NONE:         return "none";
    case RAS_HZ_SHARP_TURN:   return "sharp_turn";
    case RAS_HZ_HARD_STOP:    return "hard_stop";
    case RAS_HZ_ROAD_IMPACT:  return "road_impact";
    case RAS_HZ_OBSTACLE:     return "obstacle";
    case RAS_HZ_FWD_VEHICLE:  return "fwd_vehicle";
    case RAS_HZ_LANE_DEPARTURE:return "lane_departure";
    case RAS_HZ_CROSSWALK:    return "crosswalk";
    case RAS_HZ_PEDESTRIAN:   return "pedestrian";
    case RAS_HZ_CRASH:        return "crash";
    case RAS_HZ_SENSOR_FAULT: return "sensor_fault";
    default:                  return "?";
    }
}
