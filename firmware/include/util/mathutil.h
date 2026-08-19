/**
 * @file    mathutil.h
 * @brief   Branch-light scalar helpers shared by the fusion and control code.
 */
#ifndef RAS_MATHUTIL_H
#define RAS_MATHUTIL_H

#include <stdbool.h>
#include <stdint.h>

#define RAS_PI      3.14159265358979f
#define RAS_TWO_PI  6.28318530717959f
#define RAS_DEG2RAD (RAS_PI / 180.0f)
#define RAS_RAD2DEG (180.0f / RAS_PI)
#define RAS_INF_F   (1.0e30f)

static inline float ras_minf(float a, float b) { return (a < b) ? a : b; }
static inline float ras_maxf(float a, float b) { return (a > b) ? a : b; }
static inline float ras_absf(float a) { return (a < 0.0f) ? -a : a; }

static inline float ras_clampf(float v, float lo, float hi)
{
    return (v < lo) ? lo : ((v > hi) ? hi : v);
}

static inline float ras_signf(float v)
{
    return (v > 0.0f) ? 1.0f : ((v < 0.0f) ? -1.0f : 0.0f);
}

/** Wrap an angle to (-pi, pi]. */
float ras_wrap_pi(float angle_rad);

/** Linear interpolation, t is clamped to [0,1]. */
static inline float ras_lerpf(float a, float b, float t)
{
    return a + (b - a) * ras_clampf(t, 0.0f, 1.0f);
}

/** True when the sample looks like a usable finite number. */
bool ras_is_finite(float v);

/** Unsigned tick difference that survives a 32-bit wrap. */
static inline uint32_t ras_elapsed(uint32_t now, uint32_t past)
{
    return (uint32_t)(now - past);
}

#endif /* RAS_MATHUTIL_H */
