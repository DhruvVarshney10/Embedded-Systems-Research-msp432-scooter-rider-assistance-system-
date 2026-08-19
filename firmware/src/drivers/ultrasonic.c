#include "drivers/ultrasonic.h"
#include "hal/hal.h"
#include "ras_config.h"
#include "util/mathutil.h"

/* Minimum spacing between pings so a previous echo cannot alias into the next
 * window (max range round-trip at ~343 m/s over 4 m is ~23 ms). */
#define ULTRA_MIN_INTERVAL_MS 40u

float ultrasonic_speed_of_sound(float temp_c)
{
    /* c = 331.3 * sqrt(1 + T/273.15); the linearised form is accurate to
     * <0.1% over the operating range and avoids a sqrt in the hot path. */
    return 331.3f + 0.606f * temp_c;
}

void ultrasonic_init(ultrasonic_t *u, float ambient_temp_c)
{
    median_init(&u->median, 5u);
    u->temp_c          = ambient_temp_c;
    u->last_trigger_ms = 0u;
    u->timeouts        = 0u;
    u->readings        = 0u;
    u->waiting_echo    = false;
}

void ultrasonic_trigger(ultrasonic_t *u, ras_time_ms_t now_ms)
{
    if (ras_elapsed(now_ms, u->last_trigger_ms) < ULTRA_MIN_INTERVAL_MS) {
        return;
    }
    hal_ultrasonic_trigger();
    u->last_trigger_ms = now_ms;
    u->waiting_echo    = true;
}

bool ultrasonic_read(ultrasonic_t *u, ras_range_meas_t *out, ras_time_ms_t now_ms)
{
    out->valid = false;

    const uint32_t echo_us = hal_ultrasonic_echo_us();
    if (echo_us == 0u) {
        if (ras_elapsed(now_ms, u->last_trigger_ms) > 60u && u->waiting_echo) {
            u->timeouts++;
            u->waiting_echo = false;
        }
        return false;
    }
    u->waiting_echo = false;

    /* distance = c * t / 2, t in seconds. */
    const float c   = ultrasonic_speed_of_sound(u->temp_c);
    const float dist = c * ((float)echo_us * 1.0e-6f) * 0.5f;

    if (dist < RAS_RANGE_MIN_M || dist > RAS_RANGE_MAX_M) {
        return false;                       /* out of the honest band */
    }

    const float filtered = median_update(&u->median, dist);
    u->readings++;

    out->distance_m = filtered;
    out->sigma_m    = RAS_RANGE_R_ULTRASONIC;
    out->valid      = true;
    out->t_ms       = now_ms;
    return true;
}
