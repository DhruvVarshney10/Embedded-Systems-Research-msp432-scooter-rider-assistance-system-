/**
 * @file    matrix.h
 * @brief   Dense row-major float matrix primitives for the Kalman filters.
 *
 * All routines operate on caller-supplied storage; there is no allocation
 * anywhere in the firmware. Dimensions are runtime arguments so one code path
 * serves the 2-state attitude filter and the 4-state navigation filter.
 */
#ifndef RAS_MATRIX_H
#define RAS_MATRIX_H

#include <stdbool.h>
#include <stdint.h>

#define MAT_IDX(cols, r, c) ((uint16_t)((r) * (cols) + (c)))

/** C[n x p] = A[n x m] * B[m x p] */
void mat_mul(const float *a, const float *b, float *c,
             uint8_t n, uint8_t m, uint8_t p);

/** C[n x m] = A[n x p] * B[m x p]^T */
void mat_mul_transpose(const float *a, const float *b, float *c,
                       uint8_t n, uint8_t p, uint8_t m);

/** C = A + B, element-wise over n x m. */
void mat_add(const float *a, const float *b, float *c, uint8_t n, uint8_t m);

/** C = A - B, element-wise over n x m. */
void mat_sub(const float *a, const float *b, float *c, uint8_t n, uint8_t m);

/** C = A^T, A is n x m, C is m x n. */
void mat_transpose(const float *a, float *c, uint8_t n, uint8_t m);

/** A = I(n) */
void mat_identity(float *a, uint8_t n);

/** A = 0 over n x m. */
void mat_zero(float *a, uint8_t n, uint8_t m);

/** C = A (n x m). */
void mat_copy(const float *a, float *c, uint8_t n, uint8_t m);

/** A *= s over n x m. */
void mat_scale(float *a, float s, uint8_t n, uint8_t m);

/** A = (A + A^T) / 2 -- re-symmetrises a covariance after an update. */
void mat_symmetrize(float *a, uint8_t n);

/**
 * @brief In-place Gauss-Jordan inverse with partial pivoting.
 * @return false if the matrix is singular to working precision; @p a is then
 *         left untouched so the caller can skip the update instead of
 *         propagating NaNs into the state.
 */
bool mat_inverse(float *a, uint8_t n);

#endif /* RAS_MATRIX_H */
