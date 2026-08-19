/**
 * @file    hazard_fsm.h
 * @brief   Hazard-classification state machine and decision arbiter.
 *
 * This is the safety core. Each control cycle it:
 *   1. runs four independent detectors (sharp turn, hard stop, road impact,
 *      forward obstacle) plus crash and sensor-fault monitors over the fused
 *      perception snapshot;
 *   2. debounces and latches their outputs so a single noisy sample cannot
 *      trip -- or prematurely clear -- an alert;
 *   3. arbitrates the winners into a single system mode and a concrete action
 *      vector (throttle ceiling, brake demand, emergency-brake / drive-cut
 *      flags, rider alert pattern).
 *
 * Arbitration is strictly priority-ordered: crash > sensor fault > obstacle
 * (critical) > road impact > hard stop > sharp turn. The highest active
 * severity wins the mode; braking commands from lower-priority hazards are
 * still merged in (max) so an obstacle brake is never weakened by a
 * simultaneous sharp-turn advisory.
 */
#ifndef RAS_HAZARD_FSM_H
#define RAS_HAZARD_FSM_H

#include "ras_types.h"
#include "util/filters.h"

/** Top-level operating mode, in ascending order of intervention. */
typedef enum {
    RAS_MODE_INIT = 0,      /**< Booting / self-test not yet passed. */
    RAS_MODE_NOMINAL,       /**< No hazard, rider has full authority. */
    RAS_MODE_CAUTION,       /**< Advisory hazard, throttle gently capped. */
    RAS_MODE_WARNING,       /**< Active hazard, assisted braking engaged. */
    RAS_MODE_EMERGENCY,     /**< Critical hazard, autonomous hard braking. */
    RAS_MODE_FAULT          /**< Sensor/system fault, fail-safe limp mode. */
} ras_mode_t;

/** Per-detector debounce and latch bookkeeping. */
typedef struct {
    ras_severity_t severity;        /**< Latched output severity. */
    ras_severity_t raw_severity;    /**< Instantaneous detector output. */
    uint8_t        warn_count;
    uint8_t        crit_count;
    ras_time_ms_t  entered_ms;      /**< When the current severity latched. */
    ras_time_ms_t  latch_until_ms;  /**< Impact/crash minimum hold. */
    float          metric;
    bool           active;
} detector_state_t;

typedef struct {
    ras_mode_t       mode;
    ras_mode_t       prev_mode;
    detector_state_t det[RAS_HZ_COUNT];
    uint32_t         active_mask;       /**< Bit i set => hazard i latched. */
    ras_hazard_id_t  dominant;          /**< Hazard that set the mode. */
    ras_severity_t   dominant_severity;

    /* Derived / filtered signals owned by the FSM. */
    hpf1_t           vert_hpf;          /**< Isolates road-impact transients. */
    float            prev_vert_accel;   /**< For jerk estimation. */
    bool             prev_vert_valid;
    ras_time_ms_t    recovery_until_ms; /**< Cool-down after E-brake release. */
    ras_time_ms_t    last_ms;

    /* Closed-loop brake controller state. */
    float            brake_integral;
    slew_t           brake_slew;
    slew_t           throttle_slew;

    uint32_t         event_counter;     /**< Monotonic id for the black box. */
} hazard_fsm_t;

/** Reset every latch and controller; safe to call at any time. */
void hazard_fsm_init(hazard_fsm_t *fsm);

/**
 * @brief Advance the state machine by one control cycle.
 * @param fsm  state machine
 * @param p    fused perception snapshot for this cycle
 * @param dt   control period, seconds
 * @param out  arbitrated action vector (must not be NULL)
 */
void hazard_fsm_step(hazard_fsm_t *fsm, const ras_perception_t *p,
                     float dt, ras_action_t *out);

/** Human-readable mode name, for logging/telemetry. */
const char *ras_mode_name(ras_mode_t mode);
/** Human-readable hazard name. */
const char *ras_hazard_name(ras_hazard_id_t id);

/* Detectors are exposed individually so they can be unit-tested in isolation
 * against hand-built perception snapshots. */
ras_detection_t hz_detect_sharp_turn(const ras_perception_t *p);
ras_detection_t hz_detect_hard_stop(const ras_perception_t *p);
ras_detection_t hz_detect_road_impact(const ras_perception_t *p);
ras_detection_t hz_detect_obstacle(const ras_perception_t *p);
ras_detection_t hz_detect_fwd_vehicle(const ras_perception_t *p);
ras_detection_t hz_detect_lane_departure(const ras_perception_t *p);
ras_detection_t hz_detect_crosswalk(const ras_perception_t *p);
ras_detection_t hz_detect_pedestrian(const ras_perception_t *p);
ras_detection_t hz_detect_crash(const ras_perception_t *p);

#endif /* RAS_HAZARD_FSM_H */
