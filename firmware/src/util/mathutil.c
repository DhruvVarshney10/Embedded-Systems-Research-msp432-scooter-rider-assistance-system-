#include "util/mathutil.h"

#include <math.h>

float ras_wrap_pi(float angle_rad)
{
    while (angle_rad > RAS_PI) {
        angle_rad -= RAS_TWO_PI;
    }
    while (angle_rad <= -RAS_PI) {
        angle_rad += RAS_TWO_PI;
    }
    return angle_rad;
}

bool ras_is_finite(float v)
{
    /* isfinite() is available in <math.h> for both the host and newlib-nano. */
    return isfinite(v) != 0;
}
