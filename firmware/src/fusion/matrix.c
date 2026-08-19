#include "fusion/matrix.h"
#include "util/mathutil.h"

#define MAT_MAX_DIM 8u

void mat_mul(const float *a, const float *b, float *c,
             uint8_t n, uint8_t m, uint8_t p)
{
    for (uint8_t i = 0u; i < n; i++) {
        for (uint8_t j = 0u; j < p; j++) {
            float sum = 0.0f;
            for (uint8_t k = 0u; k < m; k++) {
                sum += a[MAT_IDX(m, i, k)] * b[MAT_IDX(p, k, j)];
            }
            c[MAT_IDX(p, i, j)] = sum;
        }
    }
}

void mat_mul_transpose(const float *a, const float *b, float *c,
                       uint8_t n, uint8_t p, uint8_t m)
{
    for (uint8_t i = 0u; i < n; i++) {
        for (uint8_t j = 0u; j < m; j++) {
            float sum = 0.0f;
            for (uint8_t k = 0u; k < p; k++) {
                sum += a[MAT_IDX(p, i, k)] * b[MAT_IDX(p, j, k)];
            }
            c[MAT_IDX(m, i, j)] = sum;
        }
    }
}

void mat_add(const float *a, const float *b, float *c, uint8_t n, uint8_t m)
{
    const uint16_t total = (uint16_t)n * (uint16_t)m;
    for (uint16_t i = 0u; i < total; i++) {
        c[i] = a[i] + b[i];
    }
}

void mat_sub(const float *a, const float *b, float *c, uint8_t n, uint8_t m)
{
    const uint16_t total = (uint16_t)n * (uint16_t)m;
    for (uint16_t i = 0u; i < total; i++) {
        c[i] = a[i] - b[i];
    }
}

void mat_transpose(const float *a, float *c, uint8_t n, uint8_t m)
{
    for (uint8_t i = 0u; i < n; i++) {
        for (uint8_t j = 0u; j < m; j++) {
            c[MAT_IDX(n, j, i)] = a[MAT_IDX(m, i, j)];
        }
    }
}

void mat_identity(float *a, uint8_t n)
{
    for (uint8_t i = 0u; i < n; i++) {
        for (uint8_t j = 0u; j < n; j++) {
            a[MAT_IDX(n, i, j)] = (i == j) ? 1.0f : 0.0f;
        }
    }
}

void mat_zero(float *a, uint8_t n, uint8_t m)
{
    const uint16_t total = (uint16_t)n * (uint16_t)m;
    for (uint16_t i = 0u; i < total; i++) {
        a[i] = 0.0f;
    }
}

void mat_copy(const float *a, float *c, uint8_t n, uint8_t m)
{
    const uint16_t total = (uint16_t)n * (uint16_t)m;
    for (uint16_t i = 0u; i < total; i++) {
        c[i] = a[i];
    }
}

void mat_scale(float *a, float s, uint8_t n, uint8_t m)
{
    const uint16_t total = (uint16_t)n * (uint16_t)m;
    for (uint16_t i = 0u; i < total; i++) {
        a[i] *= s;
    }
}

void mat_symmetrize(float *a, uint8_t n)
{
    for (uint8_t i = 0u; i < n; i++) {
        for (uint8_t j = (uint8_t)(i + 1u); j < n; j++) {
            const float avg = 0.5f * (a[MAT_IDX(n, i, j)] + a[MAT_IDX(n, j, i)]);
            a[MAT_IDX(n, i, j)] = avg;
            a[MAT_IDX(n, j, i)] = avg;
        }
    }
}

bool mat_inverse(float *a, uint8_t n)
{
    float aug[MAT_MAX_DIM * MAT_MAX_DIM * 2u];
    const uint8_t cols = (uint8_t)(2u * n);

    if (n == 0u || n > MAT_MAX_DIM) {
        return false;
    }

    /* [A | I] */
    for (uint8_t i = 0u; i < n; i++) {
        for (uint8_t j = 0u; j < n; j++) {
            aug[MAT_IDX(cols, i, j)]           = a[MAT_IDX(n, i, j)];
            aug[MAT_IDX(cols, i, j + n)]       = (i == j) ? 1.0f : 0.0f;
        }
    }

    for (uint8_t col = 0u; col < n; col++) {
        /* Partial pivot: pick the largest magnitude row at or below `col`. */
        uint8_t pivot = col;
        float   best  = ras_absf(aug[MAT_IDX(cols, col, col)]);
        for (uint8_t r = (uint8_t)(col + 1u); r < n; r++) {
            const float mag = ras_absf(aug[MAT_IDX(cols, r, col)]);
            if (mag > best) {
                best  = mag;
                pivot = r;
            }
        }
        if (best < 1.0e-12f) {
            return false;               /* singular: caller skips the update */
        }
        if (pivot != col) {
            for (uint8_t j = 0u; j < cols; j++) {
                const float tmp                 = aug[MAT_IDX(cols, col, j)];
                aug[MAT_IDX(cols, col, j)]      = aug[MAT_IDX(cols, pivot, j)];
                aug[MAT_IDX(cols, pivot, j)]    = tmp;
            }
        }

        const float inv_pivot = 1.0f / aug[MAT_IDX(cols, col, col)];
        for (uint8_t j = 0u; j < cols; j++) {
            aug[MAT_IDX(cols, col, j)] *= inv_pivot;
        }

        for (uint8_t r = 0u; r < n; r++) {
            if (r == col) {
                continue;
            }
            const float factor = aug[MAT_IDX(cols, r, col)];
            if (factor == 0.0f) {
                continue;
            }
            for (uint8_t j = 0u; j < cols; j++) {
                aug[MAT_IDX(cols, r, j)] -= factor * aug[MAT_IDX(cols, col, j)];
            }
        }
    }

    for (uint8_t i = 0u; i < n; i++) {
        for (uint8_t j = 0u; j < n; j++) {
            a[MAT_IDX(n, i, j)] = aug[MAT_IDX(cols, i, j + n)];
        }
    }
    return true;
}
