/**
 * @file    ras_types.h
 * @brief   Shared value types passed between perception, fusion and control.
 *
 * These structures are deliberately POD and hardware-independent so the whole
 * decision path can be compiled and unit-tested on a host machine.
 */
#ifndef RAS_TYPES_H
#define RAS_TYPES_H

#include <stdbool.h>
#include <stdint.h>

/** Monotonic millisecond timestamp. Wraps after ~49 days. */
typedef uint32_t ras_time_ms_t;

/** Raw, unit-converted six-axis inertial sample (body frame, NED-ish:
 *  x forward, y right, z down). */
typedef struct {
    float         ax, ay, az;   /**< Specific force, m/s^2 */
    float         gx, gy, gz;   /**< Angular rate, rad/s   */
    float         temp_c;       /**< Die temperature, degC */
    ras_time_ms_t t_ms;
    bool          valid;
} ras_imu_sample_t;

/** Attitude estimate produced by the attitude Kalman filter. */
typedef struct {
    float roll;         /**< rad, right-hand about x  */
    float pitch;        /**< rad, right-hand about y  */
    float yaw;          /**< rad, integrated + GPS course aided */
    float roll_rate;    /**< rad/s, bias-corrected    */
    float pitch_rate;   /**< rad/s                    */
    float yaw_rate;     /**< rad/s                    */
    float gyro_bias_x;  /**< rad/s                    */
    float gyro_bias_y;  /**< rad/s                    */
    bool  valid;
} ras_attitude_t;

/** Decoded GPS fix (NMEA RMC + GGA). */
typedef struct {
    double        lat_deg;
    double        lon_deg;
    float         alt_m;
    float         speed_mps;
    float         course_deg;   /**< True course over ground */
    float         hdop;
    uint8_t       sats;
    bool          fix_valid;
    ras_time_ms_t t_ms;
    uint32_t      utc_hhmmss;
} ras_gps_fix_t;

/** Output of the navigation Kalman filter, local tangent plane (N/E). */
typedef struct {
    float         north_m, east_m;
    float         vel_n, vel_e;
    float         speed_mps;
    float         heading_rad;
    float         pos_sigma_m;      /**< sqrt of largest position variance */
    bool          dead_reckoning;   /**< true while GPS is stale           */
    bool          valid;
    ras_time_ms_t t_ms;
} ras_nav_state_t;

/** Raw obstacle measurement from one ranging sensor. */
typedef struct {
    float         distance_m;
    float         sigma_m;
    bool          valid;
    ras_time_ms_t t_ms;
} ras_range_meas_t;

/** Fused forward-obstacle estimate. */
typedef struct {
    float         distance_m;
    float         closing_rate_mps;  /**< positive => closing in            */
    float         ttc_s;             /**< time to collision, INF if opening */
    bool          object_present;
    bool          valid;
    ras_time_ms_t t_ms;
} ras_obstacle_t;

/* ------------------------------------------------------------------ */
/* Forward-camera ADAS inputs                                          */
/*                                                                     */
/* Vehicle / lane / crosswalk / pedestrian detection is performed by a */
/* vision co-processor (an OpenMV / Pixy-class camera module) that     */
/* streams structured detections to the MCU over UART. The firmware    */
/* consumes those results here; it does not run the vision pipeline    */
/* itself. Every field is confidence- and timestamp-tagged so a stale  */
/* or low-confidence detection is ignored by the hazard logic.         */
/* ------------------------------------------------------------------ */

#define RAS_VISION_MAX_VEHICLES 6u

/** One detected vehicle ahead, in the camera/body frame. */
typedef struct {
    uint8_t id;                 /**< Tracker id from the vision module. */
    float   bearing_rad;        /**< +right of boresight.               */
    float   distance_m;
    float   closing_rate_mps;   /**< positive => approaching.           */
    float   lateral_offset_m;   /**< +right of our path centreline.     */
    float   ttc_s;              /**< distance / closing_rate, INF if opening */
    uint8_t confidence;         /**< 0..100                             */
    bool    in_path;            /**< true => within our travel corridor */
} ras_vehicle_t;

/** Lane-line geometry relative to the vehicle. */
typedef enum {
    RAS_LANE_DEPART_NONE = 0,
    RAS_LANE_DEPART_LEFT,
    RAS_LANE_DEPART_RIGHT
} ras_lane_departure_t;

typedef struct {
    float                left_offset_m;    /**< distance to left line, +.   */
    float                right_offset_m;   /**< distance to right line, +.  */
    float                center_offset_m;  /**< lateral dev. from centre, +right */
    float                heading_error_m;  /**< heading vs lane, rad, +right */
    float                curvature_1pm;    /**< 1/radius, +left turn.        */
    ras_lane_departure_t departure;
    uint8_t              confidence;       /**< 0..100                       */
    bool                 valid;
} ras_lane_t;

/** Painted crosswalk / stop line ahead. */
typedef struct {
    float   distance_m;
    uint8_t confidence;
    bool    present;
} ras_crosswalk_t;

/** Nearest pedestrian(s) ahead. */
typedef struct {
    float   nearest_distance_m;
    float   bearing_rad;        /**< +right of boresight.               */
    uint8_t count;
    uint8_t confidence;
    bool    in_path;            /**< true => in our travel corridor.    */
    bool    present;
} ras_pedestrian_t;

/** Consolidated vision snapshot merged from the co-processor stream. */
typedef struct {
    ras_vehicle_t    vehicles[RAS_VISION_MAX_VEHICLES];
    uint8_t          vehicle_count;
    ras_lane_t       lane;
    ras_crosswalk_t  crosswalk;
    ras_pedestrian_t pedestrian;
    uint32_t         frame_id;
    bool             valid;         /**< false while the stream is stale. */
    ras_time_ms_t    t_ms;
} ras_vision_t;

/** Everything the hazard state machine needs for one decision cycle. */
typedef struct {
    ras_imu_sample_t imu;
    ras_attitude_t   attitude;
    ras_nav_state_t  nav;
    ras_obstacle_t   obstacle;
    ras_vision_t     vision;
    float            long_accel;    /**< Gravity-compensated, m/s^2 (+fwd) */
    float            lat_accel;     /**< Gravity-compensated, m/s^2 (+rgt) */
    float            vert_accel;    /**< Gravity-compensated, m/s^2 (+dn)  */
    float            vert_jerk;     /**< m/s^3                             */
    float            speed_mps;     /**< Best available speed estimate     */
    float            battery_v;
    bool             sensors_ok;
    ras_time_ms_t    t_ms;
} ras_perception_t;

/** Severity ladder shared by every detector. */
typedef enum {
    RAS_SEV_NONE = 0,
    RAS_SEV_ADVISORY,
    RAS_SEV_WARNING,
    RAS_SEV_CRITICAL
} ras_severity_t;

/** Individual hazard sources, usable as a bitmask (1u << id). */
typedef enum {
    RAS_HZ_NONE      = 0,
    RAS_HZ_SHARP_TURN,
    RAS_HZ_HARD_STOP,
    RAS_HZ_ROAD_IMPACT,
    RAS_HZ_OBSTACLE,
    RAS_HZ_FWD_VEHICLE,
    RAS_HZ_LANE_DEPARTURE,
    RAS_HZ_CROSSWALK,
    RAS_HZ_PEDESTRIAN,
    RAS_HZ_CRASH,
    RAS_HZ_SENSOR_FAULT,
    RAS_HZ_COUNT
} ras_hazard_id_t;

#define RAS_HZ_BIT(id)  (1u << (unsigned)(id))

/** Result of one detector evaluation. */
typedef struct {
    ras_hazard_id_t id;
    ras_severity_t  severity;
    float           metric;     /**< Dominant metric that fired the detector */
    bool            active;
} ras_detection_t;

/** Alert pattern requested from the rider-facing indicators. */
typedef enum {
    RAS_ALERT_OFF = 0,
    RAS_ALERT_INFO,         /**< slow amber blink              */
    RAS_ALERT_WARN,         /**< fast amber blink + short beep */
    RAS_ALERT_CRITICAL,     /**< solid red + continuous tone   */
    RAS_ALERT_FAULT         /**< alternating red/blue          */
} ras_alert_t;

/** Command vector handed to the actuation layer each control cycle. */
typedef struct {
    float       throttle_limit;   /**< 0..1 ceiling applied to rider demand */
    float       brake_demand;     /**< 0..1 closed-loop brake command       */
    float       decel_target;     /**< m/s^2 requested deceleration         */
    bool        emergency_brake;  /**< true => open-loop maximum braking    */
    bool        cut_drive;        /**< true => motor drive disabled         */
    bool        reroute_request;  /**< true => navigation should re-plan    */
    float       steer_assist;     /**< advisory steer nudge, -1(left)..+1   */
    ras_alert_t alert;
} ras_action_t;

#endif /* RAS_TYPES_H */
