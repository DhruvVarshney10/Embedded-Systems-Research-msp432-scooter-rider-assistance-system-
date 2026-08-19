/**
 * @file    ras_config.h
 * @brief   Compile-time configuration for the Rider Assistance System (RAS).
 *
 * Every tunable constant of the perception -> fusion -> decision -> actuation
 * chain lives here so that a calibration change never requires touching logic.
 * Values are expressed in SI units unless the name says otherwise.
 *
 * Copyright (c) 2025 Dhruv Varshney. SPDX-License-Identifier: MIT
 */
#ifndef RAS_CONFIG_H
#define RAS_CONFIG_H

/* ------------------------------------------------------------------ */
/* Scheduler                                                           */
/* ------------------------------------------------------------------ */
#define RAS_TICK_HZ                 1000u   /**< SysTick base tick.            */
#define RAS_TASK_IMU_HZ              200u   /**< IMU sample + attitude filter. */
#define RAS_TASK_CONTROL_HZ           50u   /**< Hazard FSM + actuation.       */
#define RAS_TASK_RANGE_HZ             20u   /**< Ultrasonic ping cadence.      */
#define RAS_TASK_NAV_HZ               10u   /**< GPS / navigation KF.          */
#define RAS_TASK_TELEMETRY_HZ          5u   /**< Telemetry frames.             */
#define RAS_TASK_HEALTH_HZ             1u   /**< Built-in test + housekeeping. */

/** Control loop period, seconds (derived, used by the filters). */
#define RAS_DT_CONTROL              (1.0f / (float)RAS_TASK_CONTROL_HZ)
#define RAS_DT_IMU                  (1.0f / (float)RAS_TASK_IMU_HZ)
#define RAS_DT_NAV                  (1.0f / (float)RAS_TASK_NAV_HZ)

/* ------------------------------------------------------------------ */
/* Physical constants                                                  */
/* ------------------------------------------------------------------ */
#define RAS_G                       9.80665f    /**< m/s^2                     */
#define RAS_EARTH_RADIUS_M          6371000.0f  /**< Mean radius, m            */

/* ------------------------------------------------------------------ */
/* IMU (MPU-6050, six-axis)                                            */
/* ------------------------------------------------------------------ */
#define RAS_IMU_ACCEL_FS_G          4       /**< +/-4 g full scale             */
#define RAS_IMU_GYRO_FS_DPS         500     /**< +/-500 dps full scale         */
#define RAS_IMU_DLPF_CFG            3       /**< ~44 Hz accel / 42 Hz gyro     */
#define RAS_IMU_CAL_SAMPLES         512u    /**< Samples used for bias capture */
#define RAS_IMU_STATIONARY_ACC_TOL  0.35f   /**< |a|-g tolerance, m/s^2        */
#define RAS_IMU_STATIONARY_GYR_TOL  0.09f   /**< rad/s during calibration      */

/* Attitude Kalman filter tuning (per axis). */
#define RAS_ATT_Q_ANGLE             0.001f
#define RAS_ATT_Q_BIAS              0.003f
#define RAS_ATT_R_MEASURE           0.03f

/* ------------------------------------------------------------------ */
/* Navigation Kalman filter (N/E position + velocity)                  */
/* ------------------------------------------------------------------ */
#define RAS_NAV_Q_ACCEL             0.60f   /**< Accel process noise, m/s^2    */
#define RAS_NAV_R_POS_BASE          3.50f   /**< GPS position sigma, m         */
#define RAS_NAV_R_VEL_BASE          0.45f   /**< GPS velocity sigma, m/s       */
#define RAS_NAV_HDOP_SCALE          1.60f   /**< sigma = base * (1 + k*(hdop-1))*/
#define RAS_NAV_GPS_TIMEOUT_MS      3000u   /**< Dead-reckoning grace period   */
#define RAS_NAV_MIN_SATS            4u

/* ------------------------------------------------------------------ */
/* Range Kalman filter (obstacle distance + closing rate)              */
/* ------------------------------------------------------------------ */
#define RAS_RANGE_Q_ACCEL           4.0f    /**< Range accel process noise     */
#define RAS_RANGE_R_ULTRASONIC      0.05f   /**< 1-sigma, m                    */
#define RAS_RANGE_R_INFRARED        0.12f   /**< 1-sigma, m                    */
#define RAS_RANGE_MIN_M             0.03f
#define RAS_RANGE_MAX_M             4.00f
#define RAS_RANGE_STALE_MS          400u

/* ------------------------------------------------------------------ */
/* Hazard detection thresholds                                         */
/* ------------------------------------------------------------------ */
/* Sharp turn: sustained yaw rate and/or lateral acceleration.          */
#define RAS_TURN_YAWRATE_WARN       0.60f   /**< rad/s (~34 deg/s)             */
#define RAS_TURN_YAWRATE_CRIT       1.20f   /**< rad/s (~69 deg/s)             */
#define RAS_TURN_LATACC_WARN        3.50f   /**< m/s^2                         */
#define RAS_TURN_LATACC_CRIT        6.00f   /**< m/s^2                         */
#define RAS_TURN_ROLL_CRIT          0.61f   /**< rad (~35 deg lean)            */
#define RAS_TURN_MIN_SPEED          1.50f   /**< m/s, below this a turn is safe*/

/* Hard stop: longitudinal deceleration. */
#define RAS_HARDSTOP_DECEL_WARN     3.00f   /**< m/s^2                         */
#define RAS_HARDSTOP_DECEL_CRIT     5.50f   /**< m/s^2                         */

/* Road impact: vertical acceleration excursion and jerk. */
#define RAS_IMPACT_VERT_WARN        6.00f   /**< m/s^2 away from 1 g           */
#define RAS_IMPACT_VERT_CRIT        12.00f  /**< m/s^2                         */
#define RAS_IMPACT_JERK_CRIT        350.0f  /**< m/s^3                         */
#define RAS_CRASH_ACC_MAG           30.0f   /**< m/s^2 total, crash latch      */

/* Forward obstacle: distance and time-to-collision. */
#define RAS_OBST_DIST_WARN          1.20f   /**< m                             */
#define RAS_OBST_DIST_CRIT          0.45f   /**< m                             */
#define RAS_OBST_TTC_WARN           2.00f   /**< s                             */
#define RAS_OBST_TTC_CRIT           0.90f   /**< s                             */
#define RAS_OBST_MIN_CLOSING        0.10f   /**< m/s, below => no TTC estimate */

/* Forward vehicle (camera + range): collision-warning distance and TTC. */
#define RAS_FCW_DIST_WARN           6.00f
#define RAS_FCW_DIST_CRIT           2.50f
#define RAS_FCW_TTC_WARN            2.60f
#define RAS_FCW_TTC_CRIT            1.40f
#define RAS_FCW_MIN_CONFIDENCE      55u

/* Lane departure: lateral deviation from lane centre and heading error. */
#define RAS_LDW_OFFSET_WARN         0.55f
#define RAS_LDW_OFFSET_CRIT         0.85f
#define RAS_LDW_HEADING_WARN        0.14f
#define RAS_LDW_EDGE_WARN           0.20f
#define RAS_LDW_MIN_SPEED           4.00f
#define RAS_LDW_MIN_CONFIDENCE      50u
#define RAS_LDW_STEER_GAIN          0.90f

/* Crosswalk / stop line: slow-down advisory then caution on approach. */
#define RAS_CROSSWALK_DIST_WARN     8.00f
#define RAS_CROSSWALK_DIST_CRIT     3.00f
#define RAS_CROSSWALK_MIN_SPEED     1.50f
#define RAS_CROSSWALK_MIN_CONFIDENCE 50u

/* Pedestrian: warning then autonomous braking as they get close / in path. */
#define RAS_PED_DIST_WARN           7.00f
#define RAS_PED_DIST_CRIT           3.50f
#define RAS_PED_MIN_CONFIDENCE      55u

/* Vision stream liveness. */
#define RAS_VISION_STALE_MS         300u

/* Debounce: consecutive control cycles a condition must hold. */
#define RAS_DEBOUNCE_WARN_CYCLES    3u
#define RAS_DEBOUNCE_CRIT_CYCLES    2u
/* Minimum dwell in a hazard state before it may be cleared, ms. */
#define RAS_HAZARD_MIN_DWELL_MS     300u
/* Impact / crash events latch for this long, ms. */
#define RAS_IMPACT_LATCH_MS         2000u
#define RAS_CRASH_LATCH_MS          10000u
/* Cool-down after an emergency brake release, ms. */
#define RAS_RECOVERY_MS             1500u

/* ------------------------------------------------------------------ */
/* Actuation                                                           */
/* ------------------------------------------------------------------ */
#define RAS_PWM_HZ                  20000u  /**< 20 kHz, above audible band    */
#define RAS_PWM_RESOLUTION          1000u   /**< Timer ticks per period        */
#define RAS_MOTOR_SLEW_PER_S        2.50f   /**< Max throttle change, 1/s      */
#define RAS_BRAKE_SLEW_PER_S        6.00f   /**< Max brake change, 1/s         */
#define RAS_BRAKE_KP                0.22f   /**< PI gain on decel error        */
#define RAS_BRAKE_KI                0.45f
#define RAS_BRAKE_I_LIMIT           0.60f   /**< Anti-windup clamp             */
#define RAS_BRAKE_DECEL_TARGET_WARN 2.50f   /**< m/s^2 commanded on WARNING    */
#define RAS_BRAKE_DECEL_TARGET_CRIT 6.50f   /**< m/s^2 commanded on CRITICAL   */
#define RAS_BRAKE_EMERGENCY_DUTY    1.00f   /**< Open-loop floor in E-brake    */
#define RAS_THROTTLE_LIMIT_CAUTION  0.60f
#define RAS_THROTTLE_LIMIT_WARNING  0.30f

/* ------------------------------------------------------------------ */
/* Safety / watchdog                                                   */
/* ------------------------------------------------------------------ */
#define RAS_WDT_TIMEOUT_MS          256u
#define RAS_SENSOR_TIMEOUT_MS       250u    /**< IMU silence => fault          */
#define RAS_MAX_CONSEC_I2C_ERRORS   5u
#define RAS_BATTERY_LOW_V           10.5f
#define RAS_BATTERY_CRIT_V          9.60f

/* ------------------------------------------------------------------ */
/* Telemetry                                                           */
/* ------------------------------------------------------------------ */
#define RAS_TELEMETRY_MAGIC         0x5241u /**< 'R','A'                       */
#define RAS_TELEMETRY_VERSION       2u
#define RAS_EVENT_LOG_DEPTH         32u

#endif /* RAS_CONFIG_H */
