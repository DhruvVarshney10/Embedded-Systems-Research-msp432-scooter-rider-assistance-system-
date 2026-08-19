#include "fusion/kalman.h"
#include "fusion/matrix.h"
#include "util/mathutil.h"

#include <stddef.h>

bool kf_init(kf_t *kf, uint8_t n, uint8_t m)
{
    if (kf == NULL || n == 0u || n > KF_MAX_STATE || m == 0u || m > KF_MAX_MEAS) {
        return false;
    }
    kf->n = n;
    kf->m = m;

    for (uint8_t i = 0u; i < KF_MAX_STATE; i++) {
        kf->x[i] = 0.0f;
    }
    mat_zero(kf->P, KF_MAX_STATE, KF_MAX_STATE);
    mat_zero(kf->Q, KF_MAX_STATE, KF_MAX_STATE);
    mat_zero(kf->B, KF_MAX_STATE, KF_MAX_STATE);
    mat_zero(kf->H, KF_MAX_MEAS,  KF_MAX_STATE);
    mat_zero(kf->R, KF_MAX_MEAS,  KF_MAX_MEAS);
    mat_identity(kf->F, n);

    for (uint8_t i = 0u; i < KF_MAX_MEAS; i++) {
        kf->innovation[i] = 0.0f;
    }
    kf->nis                  = 0.0f;
    kf->last_update_accepted = false;
    kf->rejected_updates     = 0u;
    return true;
}

void kf_set_state(kf_t *kf, const float *x)
{
    for (uint8_t i = 0u; i < kf->n; i++) {
        kf->x[i] = x[i];
    }
}

void kf_set_covariance(kf_t *kf, const float *p)
{
    mat_copy(p, kf->P, kf->n, kf->n);
}

void kf_set_transition(kf_t *kf, const float *f)
{
    mat_copy(f, kf->F, kf->n, kf->n);
}

void kf_set_process_noise(kf_t *kf, const float *q)
{
    mat_copy(q, kf->Q, kf->n, kf->n);
}

void kf_set_measurement(kf_t *kf, const float *h)
{
    mat_copy(h, kf->H, kf->m, kf->n);
}

void kf_set_measurement_noise(kf_t *kf, const float *r)
{
    mat_copy(r, kf->R, kf->m, kf->m);
}

void kf_predict(kf_t *kf, const float *u)
{
    const uint8_t n = kf->n;
    float xn[KF_MAX_STATE];
    float tmp[KF_MAX_STATE * KF_MAX_STATE];
    float fp [KF_MAX_STATE * KF_MAX_STATE];

    /* x = F x */
    for (uint8_t i = 0u; i < n; i++) {
        float sum = 0.0f;
        for (uint8_t j = 0u; j < n; j++) {
            sum += kf->F[MAT_IDX(n, i, j)] * kf->x[j];
        }
        xn[i] = sum;
    }
    /* x += B u */
    if (u != NULL) {
        for (uint8_t i = 0u; i < n; i++) {
            float sum = 0.0f;
            for (uint8_t j = 0u; j < n; j++) {
                sum += kf->B[MAT_IDX(n, i, j)] * u[j];
            }
            xn[i] += sum;
        }
    }
    for (uint8_t i = 0u; i < n; i++) {
        kf->x[i] = xn[i];
    }

    /* P = F P F' + Q */
    mat_mul(kf->F, kf->P, fp, n, n, n);
    mat_mul_transpose(fp, kf->F, tmp, n, n, n);
    mat_add(tmp, kf->Q, kf->P, n, n);
    mat_symmetrize(kf->P, n);
}

bool kf_update(kf_t *kf, const float *z, float gate_nis)
{
    const uint8_t n = kf->n;
    const uint8_t m = kf->m;

    float ht  [KF_MAX_STATE * KF_MAX_MEAS];
    float pht [KF_MAX_STATE * KF_MAX_MEAS];
    float s   [KF_MAX_MEAS  * KF_MAX_MEAS];
    float hpht[KF_MAX_MEAS  * KF_MAX_MEAS];
    float k   [KF_MAX_STATE * KF_MAX_MEAS];
    float y   [KF_MAX_MEAS];

    kf->last_update_accepted = false;

    /* y = z - H x */
    for (uint8_t i = 0u; i < m; i++) {
        float pred = 0.0f;
        for (uint8_t j = 0u; j < n; j++) {
            pred += kf->H[MAT_IDX(n, i, j)] * kf->x[j];
        }
        y[i] = z[i] - pred;
        kf->innovation[i] = y[i];
    }

    /* S = H P H' + R */
    mat_transpose(kf->H, ht, m, n);          /* ht is n x m */
    mat_mul(kf->P, ht, pht, n, n, m);        /* pht is n x m */
    mat_mul(kf->H, pht, hpht, m, n, m);      /* hpht is m x m */
    mat_add(hpht, kf->R, s, m, m);

    float s_inv[KF_MAX_MEAS * KF_MAX_MEAS];
    mat_copy(s, s_inv, m, m);
    if (!mat_inverse(s_inv, m)) {
        kf->rejected_updates++;
        return false;
    }

    /* NIS = y' S^-1 y -- the standard chi-square consistency statistic. */
    float nis = 0.0f;
    for (uint8_t i = 0u; i < m; i++) {
        float acc = 0.0f;
        for (uint8_t j = 0u; j < m; j++) {
            acc += s_inv[MAT_IDX(m, i, j)] * y[j];
        }
        nis += y[i] * acc;
    }
    kf->nis = nis;
    if (gate_nis > 0.0f && nis > gate_nis) {
        kf->rejected_updates++;              /* outlier: keep the prediction */
        return false;
    }

    /* K = P H' S^-1 */
    mat_mul(pht, s_inv, k, n, m, m);

    /* x += K y */
    for (uint8_t i = 0u; i < n; i++) {
        float acc = 0.0f;
        for (uint8_t j = 0u; j < m; j++) {
            acc += k[MAT_IDX(m, i, j)] * y[j];
        }
        kf->x[i] += acc;
    }

    /* Joseph form: P = (I - K H) P (I - K H)' + K R K' */
    float kh  [KF_MAX_STATE * KF_MAX_STATE];
    float ikh [KF_MAX_STATE * KF_MAX_STATE] = {0};
    float ident[KF_MAX_STATE * KF_MAX_STATE];
    float t1  [KF_MAX_STATE * KF_MAX_STATE];
    float t2  [KF_MAX_STATE * KF_MAX_STATE];
    float kr  [KF_MAX_STATE * KF_MAX_MEAS];
    float krk [KF_MAX_STATE * KF_MAX_STATE];

    mat_mul(k, kf->H, kh, n, m, n);
    mat_identity(ident, n);
    mat_sub(ident, kh, ikh, n, n);

    mat_mul(ikh, kf->P, t1, n, n, n);
    mat_mul_transpose(t1, ikh, t2, n, n, n);

    mat_mul(k, kf->R, kr, n, m, m);
    mat_mul_transpose(kr, k, krk, n, m, n);

    mat_add(t2, krk, kf->P, n, n);
    mat_symmetrize(kf->P, n);

    kf->last_update_accepted = true;
    return true;
}

bool kf_update_scalar(kf_t *kf, uint8_t row, float z, float r, float gate_nis)
{
    const uint8_t n = kf->n;
    if (row >= kf->m) {
        return false;
    }

    const float *h = &kf->H[MAT_IDX(n, row, 0)];
    float ph[KF_MAX_STATE];

    /* y = z - h x */
    float pred = 0.0f;
    for (uint8_t j = 0u; j < n; j++) {
        pred += h[j] * kf->x[j];
    }
    const float y = z - pred;

    /* Ph = P h', s = h P h' + r */
    float s = r;
    for (uint8_t i = 0u; i < n; i++) {
        float acc = 0.0f;
        for (uint8_t j = 0u; j < n; j++) {
            acc += kf->P[MAT_IDX(n, i, j)] * h[j];
        }
        ph[i] = acc;
        s += h[i] * acc;
    }
    if (s < 1.0e-12f) {
        kf->rejected_updates++;
        kf->last_update_accepted = false;
        return false;
    }

    const float nis = (y * y) / s;
    kf->nis               = nis;
    kf->innovation[row]   = y;
    if (gate_nis > 0.0f && nis > gate_nis) {
        kf->rejected_updates++;
        kf->last_update_accepted = false;
        return false;
    }

    /* K = P h' / s, x += K y, Joseph update with a rank-1 H. */
    float kgain[KF_MAX_STATE];
    for (uint8_t i = 0u; i < n; i++) {
        kgain[i]  = ph[i] / s;
        kf->x[i] += kgain[i] * y;
    }

    float ikh[KF_MAX_STATE * KF_MAX_STATE] = {0};
    for (uint8_t i = 0u; i < n; i++) {
        for (uint8_t j = 0u; j < n; j++) {
            const float delta = (i == j) ? 1.0f : 0.0f;
            ikh[MAT_IDX(n, i, j)] = delta - kgain[i] * h[j];
        }
    }

    float t1[KF_MAX_STATE * KF_MAX_STATE];
    float t2[KF_MAX_STATE * KF_MAX_STATE];
    mat_mul(ikh, kf->P, t1, n, n, n);
    mat_mul_transpose(t1, ikh, t2, n, n, n);
    for (uint8_t i = 0u; i < n; i++) {
        for (uint8_t j = 0u; j < n; j++) {
            t2[MAT_IDX(n, i, j)] += kgain[i] * r * kgain[j];
        }
    }
    mat_copy(t2, kf->P, n, n);
    mat_symmetrize(kf->P, n);

    kf->last_update_accepted = true;
    return true;
}

float kf_max_variance(const kf_t *kf)
{
    float worst = 0.0f;
    for (uint8_t i = 0u; i < kf->n; i++) {
        const float v = kf->P[MAT_IDX(kf->n, i, i)];
        if (v > worst) {
            worst = v;
        }
    }
    return worst;
}
