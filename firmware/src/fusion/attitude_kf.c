#include "fusion/attitude_kf.h"
#include "fusion/matrix.h"
#include "ras_config.h"
#include "util/mathutil.h"

#include <math.h>
#include <stddef.h>

/* Chi-square gate at 1 dof, p = 0.999 -> 10.8. Anything above that is a
 * manoeuvre or a road impact, not gravity, so the accel update is dropped and
 * the filter coasts on the gyro. This is what keeps a pothole from tipping the
 * attitude estimate. */
#define ATT_NIS_GATE 10.8f

/* Accel updates are only trusted while |a| is within this tight band of 1 g.
 * A sustained corner at ~0.7 g reads |a| ~ 1.22 g; keeping the band at 1.12 g
 * rejects that centripetal component so it cannot be mistaken for a gravity
 * tilt, which is what otherwise corrupts roll and lets the bias state wind up. */
#define ATT_ACC_LOW  (0.88f * RAS_G)
#define ATT_ACC_HIGH (1.12f * RAS_G)

/* Physically plausible gyro bias for an MPU-6050 is well under 5 deg/s. Clamp
 * the estimated bias to this so a run of bad accel updates cannot drive the
 * angle state away at a large, unrecoverable rate. */
#define ATT_MAX_BIAS (0.09f)          /* rad/s, ~5.2 deg/s */

/* If the accel update is gated out for this many consecutive cycles the filter
 * is assumed to have diverged (or lost lock); its angle covariance is inflated
 * so the next in-band accel reading can re-acquire instead of being rejected
 * forever by the innovation gate. */
#define ATT_RELOCK_CYCLES 40u
#define ATT_RELOCK_P      1.0f

/* Course aiding: gain per update and the speed below which it is disabled. */
#define ATT_COURSE_GAIN      0.08f
#define ATT_COURSE_MIN_SPEED 2.0f

static void axis_init(kf_t *kf, float q_angle, float q_bias, float r)
{
    (void)kf_init(kf, 2u, 1u);

    const float p0[4] = { 1.0f, 0.0f,
                          0.0f, 1.0f };
    const float h [2] = { 1.0f, 0.0f };
    const float rr[1] = { r };

    kf_set_covariance(kf, p0);
    kf_set_measurement(kf, h);
    kf_set_measurement_noise(kf, rr);

    /* Q is rebuilt every step because it scales with dt. */
    kf->Q[MAT_IDX(2, 0, 0)] = q_angle;
    kf->Q[MAT_IDX(2, 1, 1)] = q_bias;
}

static void axis_step(kf_t *kf, float rate, float measured_angle, float dt,
                      float q_angle, float q_bias, bool trust_accel,
                      uint16_t *reject_streak, uint32_t *reject_counter)
{
    /* x = [angle, bias];  angle += (rate - bias) * dt */
    const float f[4] = { 1.0f, -dt,
                         0.0f,  1.0f };
    kf_set_transition(kf, f);

    const float q[4] = { q_angle * dt, 0.0f,
                         0.0f,         q_bias * dt };
    kf_set_process_noise(kf, q);

    /* Control term injects the measured angular rate. */
    mat_zero(kf->B, 2u, 2u);
    kf->B[MAT_IDX(2, 0, 0)] = dt;
    const float u[2] = { rate, 0.0f };

    kf_predict(kf, u);
    kf->x[0] = ras_wrap_pi(kf->x[0]);
    /* Keep the bias estimate physically bounded so it cannot drive a runaway. */
    kf->x[1] = ras_clampf(kf->x[1], -ATT_MAX_BIAS, ATT_MAX_BIAS);

    bool accepted = false;
    if (trust_accel) {
        /* If we have been rejecting accel for a while, the estimate has likely
         * diverged; inflate the angle variance so this in-band reading can
         * re-acquire instead of being gated out as an "outlier" forever. */
        if (*reject_streak >= ATT_RELOCK_CYCLES) {
            kf->P[MAT_IDX(2, 0, 0)] += ATT_RELOCK_P;
        }
        /* Innovation is wrapped so a +/-pi crossing does not look like a
         * 6-radian outlier. */
        const float innov = ras_wrap_pi(measured_angle - kf->x[0]);
        const float z     = kf->x[0] + innov;
        accepted = kf_update(kf, &z, ATT_NIS_GATE);
        kf->x[0] = ras_wrap_pi(kf->x[0]);
        kf->x[1] = ras_clampf(kf->x[1], -ATT_MAX_BIAS, ATT_MAX_BIAS);
    }

    if (accepted) {
        *reject_streak = 0u;
    } else {
        if (*reject_streak < 0xFFFFu) {
            (*reject_streak)++;
        }
        if (reject_counter != NULL) {
            (*reject_counter)++;
        }
    }
}

void attitude_accel_angles(float ax, float ay, float az,
                           float *roll, float *pitch)
{
    /* Convention: at level rest the accelerometer reports the gravity vector
     * directly, (0, 0, +g), on the firmware body frame (x fwd, y right,
     * z down). Rolling right puts +g*sin(roll) on y; pitching nose-up puts
     * -g*sin(pitch) on x. */
    *roll  = atan2f(ay, az);
    *pitch = atan2f(-ax, sqrtf(ay * ay + az * az));
}

void attitude_kf_init(attitude_kf_t *att)
{
    att->q_angle   = RAS_ATT_Q_ANGLE;
    att->q_bias    = RAS_ATT_Q_BIAS;
    att->r_measure = RAS_ATT_R_MEASURE;

    axis_init(&att->roll_kf,  att->q_angle, att->q_bias, att->r_measure);
    axis_init(&att->pitch_kf, att->q_angle, att->q_bias, att->r_measure);

    att->yaw                 = 0.0f;
    att->yaw_bias            = 0.0f;
    att->yaw_rate            = 0.0f;
    att->initialised         = false;
    att->roll_reject_streak  = 0u;
    att->pitch_reject_streak = 0u;
    att->accel_rejects       = 0u;
}

void attitude_kf_seed(attitude_kf_t *att, const ras_imu_sample_t *imu)
{
    float roll, pitch;
    attitude_accel_angles(imu->ax, imu->ay, imu->az, &roll, &pitch);

    att->roll_kf.x[0]  = roll;
    att->roll_kf.x[1]  = 0.0f;
    att->pitch_kf.x[0] = pitch;
    att->pitch_kf.x[1] = 0.0f;
    att->yaw           = 0.0f;
    att->initialised   = true;
}

void attitude_kf_step(attitude_kf_t *att, const ras_imu_sample_t *imu,
                      float dt, ras_attitude_t *out)
{
    if (!imu->valid || dt <= 0.0f) {
        if (out != NULL) {
            out->valid = false;
        }
        return;
    }
    if (!att->initialised) {
        attitude_kf_seed(att, imu);
    }
    if (dt > 0.1f) {
        dt = 0.1f;              /* a scheduling hiccup must not blow up P */
    }

    const float mag = sqrtf(imu->ax * imu->ax +
                            imu->ay * imu->ay +
                            imu->az * imu->az);
    const bool trust_accel = (mag > ATT_ACC_LOW) && (mag < ATT_ACC_HIGH);

    float acc_roll = 0.0f, acc_pitch = 0.0f;
    if (trust_accel) {
        attitude_accel_angles(imu->ax, imu->ay, imu->az, &acc_roll, &acc_pitch);
    }

    axis_step(&att->roll_kf,  imu->gx, acc_roll,  dt,
              att->q_angle, att->q_bias, trust_accel,
              &att->roll_reject_streak, &att->accel_rejects);
    axis_step(&att->pitch_kf, imu->gy, acc_pitch, dt,
              att->q_angle, att->q_bias, trust_accel,
              &att->pitch_reject_streak, NULL);

    att->yaw_rate = imu->gz - att->yaw_bias;
    att->yaw      = ras_wrap_pi(att->yaw + att->yaw_rate * dt);

    if (out != NULL) {
        out->roll        = att->roll_kf.x[0];
        out->pitch       = att->pitch_kf.x[0];
        out->yaw         = att->yaw;
        out->gyro_bias_x = att->roll_kf.x[1];
        out->gyro_bias_y = att->pitch_kf.x[1];
        out->roll_rate   = imu->gx - out->gyro_bias_x;
        out->pitch_rate  = imu->gy - out->gyro_bias_y;
        out->yaw_rate    = att->yaw_rate;
        out->valid       = true;
    }
}

void attitude_kf_apply_course(attitude_kf_t *att, float course_rad,
                              float speed_mps)
{
    if (speed_mps < ATT_COURSE_MIN_SPEED) {
        return;                 /* course is meaningless at walking pace */
    }
    const float err = ras_wrap_pi(course_rad - att->yaw);
    att->yaw = ras_wrap_pi(att->yaw + ATT_COURSE_GAIN * err);
}

void attitude_remove_gravity(const ras_attitude_t *att,
                             float ax, float ay, float az,
                             float *lon, float *lat, float *vert)
{
    const float sr = sinf(att->roll),  cr = cosf(att->roll);
    const float sp = sinf(att->pitch), cp = cosf(att->pitch);

    /* Gravity vector projected into the body frame under the +g-down
     * convention (matches attitude_accel_angles above). */
    const float gx = -RAS_G * sp;
    const float gy =  RAS_G * cp * sr;
    const float gz =  RAS_G * cp * cr;

    *lon  = ax - gx;
    *lat  = ay - gy;
    *vert = az - gz;
}
