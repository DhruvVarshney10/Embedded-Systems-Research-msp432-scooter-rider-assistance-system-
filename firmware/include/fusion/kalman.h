/**
 * @file    kalman.h
 * @brief   Fixed-capacity linear Kalman filter with Joseph-form covariance
 *          update and chi-square innovation gating.
 *
 * One implementation backs all three estimators in the system:
 *   - attitude  : 2 states (angle, gyro bias) x 2 axes, 1 measurement
 *   - navigation: 4 states (N, E, vN, vE),            up to 4 measurements
 *   - ranging   : 2 states (distance, closing rate),  1 measurement
 *
 * The Joseph form costs one extra n x n multiply per update but keeps P
 * positive-semidefinite when measurements arrive at wildly different rates,
 * which is exactly the case here (200 Hz IMU against a 1 Hz GPS).
 */
#ifndef RAS_KALMAN_H
#define RAS_KALMAN_H

#include <stdbool.h>
#include <stdint.h>

#define KF_MAX_STATE 4u
#define KF_MAX_MEAS  4u

typedef struct {
    uint8_t n;                                  /**< State dimension.        */
    uint8_t m;                                  /**< Measurement dimension.  */

    float x[KF_MAX_STATE];                      /**< State estimate.         */
    float P[KF_MAX_STATE * KF_MAX_STATE];       /**< Estimate covariance.    */
    float F[KF_MAX_STATE * KF_MAX_STATE];       /**< State transition.       */
    float Q[KF_MAX_STATE * KF_MAX_STATE];       /**< Process noise.          */
    float B[KF_MAX_STATE * KF_MAX_STATE];       /**< Control matrix.         */
    float H[KF_MAX_MEAS  * KF_MAX_STATE];       /**< Measurement model.      */
    float R[KF_MAX_MEAS  * KF_MAX_MEAS];        /**< Measurement noise.      */

    float innovation[KF_MAX_MEAS];              /**< z - H x, last update.   */
    float nis;                                  /**< Normalised innov. sq.   */
    bool  last_update_accepted;
    uint32_t rejected_updates;                  /**< Gate rejections seen.   */
} kf_t;

/** Zero the filter and size it. Returns false on an unsupported dimension. */
bool kf_init(kf_t *kf, uint8_t n, uint8_t m);

/** Convenience setters (row-major, caller-sized to n x n / m x n / m x m). */
void kf_set_state(kf_t *kf, const float *x);
void kf_set_covariance(kf_t *kf, const float *p);
void kf_set_transition(kf_t *kf, const float *f);
void kf_set_process_noise(kf_t *kf, const float *q);
void kf_set_measurement(kf_t *kf, const float *h);
void kf_set_measurement_noise(kf_t *kf, const float *r);

/** x = F x (+ B u when @p u is non-NULL); P = F P F' + Q. */
void kf_predict(kf_t *kf, const float *u);

/**
 * @brief Standard measurement update.
 * @param z          measurement vector, length m
 * @param gate_nis   chi-square gate on the normalised innovation squared;
 *                   pass 0 to disable gating.
 * @return true if the update was applied, false if it was gated out or the
 *         innovation covariance was singular.
 */
bool kf_update(kf_t *kf, const float *z, float gate_nis);

/**
 * @brief Scalar update against row @p row of H, used when measurements from
 *        different sensors arrive at different instants (sequential update).
 */
bool kf_update_scalar(kf_t *kf, uint8_t row, float z, float r, float gate_nis);

/** Largest diagonal entry of P -- a cheap "how confident am I" scalar. */
float kf_max_variance(const kf_t *kf);

#endif /* RAS_KALMAN_H */
