/**
 * @file    attitude_kf.h
 * @brief   Two-axis attitude estimator: gyro-driven prediction, accelerometer
 *          correction, on-line gyro bias observation.
 *
 * Frame convention (documented once, used everywhere):
 *   body x = forward, y = right, z = down (right-handed).
 *   At rest and level the accelerometer reads the gravity vector directly,
 *   (0, 0, +g) (z is down); rolling right puts +g*sin(roll) on the y axis.
 *   roll  (phi)   : right-hand rotation about x, right side down is positive.
 *   pitch (theta) : right-hand rotation about y, nose up is positive.
 *   yaw   (psi)   : right-hand rotation about z, clockwise from above.
 *
 * Roll and pitch each run an independent 2-state filter [angle, gyro_bias].
 * Yaw is integrated from the z gyro and slowly slaved to GPS course-over-
 * ground whenever the vehicle is moving fast enough for the course to be
 * meaningful -- a six-axis IMU cannot observe heading on its own.
 */
#ifndef RAS_ATTITUDE_KF_H
#define RAS_ATTITUDE_KF_H

#include "fusion/kalman.h"
#include "ras_types.h"

typedef struct {
    kf_t  roll_kf;          /**< [roll,  bias_x] */
    kf_t  pitch_kf;         /**< [pitch, bias_y] */
    float yaw;              /**< rad, wrapped to (-pi, pi] */
    float yaw_bias;         /**< rad/s, estimated from stationary periods */
    float yaw_rate;         /**< rad/s, bias corrected */
    float q_angle;
    float q_bias;
    float r_measure;
    bool  initialised;
    uint16_t roll_reject_streak;   /**< Consecutive gated roll accel updates.  */
    uint16_t pitch_reject_streak;  /**< Consecutive gated pitch accel updates. */
    uint32_t accel_rejects;        /**< Accel updates gated out as non-gravity. */
} attitude_kf_t;

/** Reset the estimator; tuning comes from ras_config.h. */
void attitude_kf_init(attitude_kf_t *att);

/**
 * @brief Seed roll/pitch directly from an accelerometer sample.
 *        Called once after power-on self-test while the vehicle is still.
 */
void attitude_kf_seed(attitude_kf_t *att, const ras_imu_sample_t *imu);

/**
 * @brief Run one predict/update cycle.
 * @param dt   time since the previous call, seconds
 * @param out  populated attitude estimate (may be NULL)
 */
void attitude_kf_step(attitude_kf_t *att, const ras_imu_sample_t *imu,
                      float dt, ras_attitude_t *out);

/**
 * @brief Blend GPS course-over-ground into the yaw estimate.
 * @param course_rad  true course, rad
 * @param speed_mps   ground speed; the correction is ignored below 2 m/s
 *                    where course noise dominates.
 */
void attitude_kf_apply_course(attitude_kf_t *att, float course_rad,
                              float speed_mps);

/** Accelerometer-only roll/pitch, exposed for test and for the seed path. */
void attitude_accel_angles(float ax, float ay, float az,
                           float *roll, float *pitch);

/**
 * @brief Remove the gravity projection from a raw specific-force sample.
 * @return longitudinal (+forward), lateral (+right) and vertical (+down)
 *         linear acceleration in m/s^2.
 */
void attitude_remove_gravity(const ras_attitude_t *att,
                             float ax, float ay, float az,
                             float *lon, float *lat, float *vert);

#endif /* RAS_ATTITUDE_KF_H */
