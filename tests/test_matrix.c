/* Unit tests for the matrix primitives and the generic Kalman filter. */
#include "fusion/kalman.h"
#include "fusion/matrix.h"
#include "test_framework.h"

TF_INIT();

static void test_identity_mul(void)
{
    float a[9] = { 1, 2, 3, 4, 5, 6, 7, 8, 9 };
    float i[9]; mat_identity(i, 3);
    float c[9]; mat_mul(a, i, c, 3, 3, 3);
    for (int k = 0; k < 9; k++) { CHECK_NEAR(c[k], a[k], 1e-6f); }
}

static void test_transpose(void)
{
    float a[6] = { 1, 2, 3, 4, 5, 6 };   /* 2x3 */
    float t[6]; mat_transpose(a, t, 2, 3);
    CHECK_NEAR(t[MAT_IDX(2,0,0)], 1, 1e-6f);
    CHECK_NEAR(t[MAT_IDX(2,1,0)], 2, 1e-6f);
    CHECK_NEAR(t[MAT_IDX(2,0,1)], 4, 1e-6f);
}

static void test_inverse(void)
{
    float a[4] = { 4, 7, 2, 6 };
    float inv[4]; mat_copy(a, inv, 2, 2);
    CHECK(mat_inverse(inv, 2));
    float prod[4]; mat_mul(a, inv, prod, 2, 2, 2);
    CHECK_NEAR(prod[0], 1, 1e-4f); CHECK_NEAR(prod[1], 0, 1e-4f);
    CHECK_NEAR(prod[2], 0, 1e-4f); CHECK_NEAR(prod[3], 1, 1e-4f);
}

static void test_singular_inverse(void)
{
    float a[4] = { 1, 2, 2, 4 };         /* rank 1 */
    CHECK(!mat_inverse(a, 2));           /* must refuse, leaving state usable */
}

static void test_kf_converges(void)
{
    /* 1-state random-walk filter tracking a constant measurement. */
    kf_t kf; CHECK(kf_init(&kf, 1, 1));
    float p[1] = { 10.0f }; kf_set_covariance(&kf, p);
    float f[1] = { 1.0f };  kf_set_transition(&kf, f);
    float q[1] = { 0.001f };kf_set_process_noise(&kf, q);
    float h[1] = { 1.0f };  kf_set_measurement(&kf, h);
    float r[1] = { 0.1f };  kf_set_measurement_noise(&kf, r);

    for (int i = 0; i < 50; i++) {
        kf_predict(&kf, NULL);
        float z[1] = { 5.0f };
        kf_update(&kf, z, 0.0f);
    }
    CHECK_NEAR(kf.x[0], 5.0f, 0.05f);
    CHECK(kf_max_variance(&kf) < 1.0f);   /* covariance shrank */
}

static void test_kf_gate_rejects_outlier(void)
{
    kf_t kf; kf_init(&kf, 1, 1);
    float p[1] = { 1.0f }; kf_set_covariance(&kf, p);
    float f[1] = { 1.0f }; kf_set_transition(&kf, f);
    float q[1] = { 0.0f }; kf_set_process_noise(&kf, q);
    float h[1] = { 1.0f }; kf_set_measurement(&kf, h);
    float r[1] = { 0.1f }; kf_set_measurement_noise(&kf, r);

    kf_predict(&kf, NULL);
    float good[1] = { 1.0f }; kf_update(&kf, good, 9.0f);
    const float before = kf.x[0];
    kf_predict(&kf, NULL);
    float outlier[1] = { 100.0f };
    const bool applied = kf_update(&kf, outlier, 9.0f);
    CHECK(!applied);                       /* gate rejected it */
    CHECK(kf.rejected_updates > 0u);
    CHECK_NEAR(kf.x[0], before, 0.2f);     /* state barely moved */
}

int main(void)
{
    printf("test_matrix / kalman:\n");
    RUN_TEST(test_identity_mul);
    RUN_TEST(test_transpose);
    RUN_TEST(test_inverse);
    RUN_TEST(test_singular_inverse);
    RUN_TEST(test_kf_converges);
    RUN_TEST(test_kf_gate_rejects_outlier);
    TF_SUMMARY();
}
