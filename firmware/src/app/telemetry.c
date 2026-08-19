#include "app/telemetry.h"
#include "ras_config.h"
#include "util/crc.h"
#include "util/mathutil.h"

#include <string.h>

static int16_t sat_i16(float v)
{
    if (v > 32767.0f)  { return 32767; }
    if (v < -32768.0f) { return -32768; }
    return (int16_t)v;
}

static uint16_t sat_u16(float v)
{
    if (v > 65535.0f) { return 65535u; }
    if (v < 0.0f)     { return 0u; }
    return (uint16_t)v;
}

size_t telemetry_build(telemetry_frame_t *frame, const ras_perception_t *p,
                       const hazard_fsm_t *fsm, const ras_action_t *act)
{
    frame->magic       = RAS_TELEMETRY_MAGIC;
    frame->version     = (uint8_t)RAS_TELEMETRY_VERSION;
    frame->mode        = (uint8_t)fsm->mode;
    frame->t_ms        = p->t_ms;

    frame->roll_cdeg   = sat_i16(p->attitude.roll  * RAS_RAD2DEG * 100.0f);
    frame->pitch_cdeg  = sat_i16(p->attitude.pitch * RAS_RAD2DEG * 100.0f);
    frame->yaw_cdeg    = sat_i16(p->attitude.yaw   * RAS_RAD2DEG * 100.0f);

    frame->long_acc_mg = sat_i16(p->long_accel / RAS_G * 1000.0f);
    frame->lat_acc_mg  = sat_i16(p->lat_accel  / RAS_G * 1000.0f);
    frame->vert_acc_mg = sat_i16(p->vert_accel / RAS_G * 1000.0f);

    frame->speed_cms   = sat_u16(p->speed_mps * 100.0f);
    frame->obstacle_cm = sat_u16(p->obstacle.distance_m * 100.0f);
    frame->ttc_cs      = (p->obstacle.ttc_s >= 300.0f) ? -1
                         : sat_i16(p->obstacle.ttc_s * 100.0f);

    frame->active_mask = (uint16_t)fsm->active_mask;
    frame->dominant    = (uint8_t)fsm->dominant;
    frame->brake_pct   = (uint8_t)(ras_clampf(act->brake_demand, 0.0f, 1.0f) * 100.0f);
    frame->throttle_pct= (uint8_t)(ras_clampf(act->throttle_limit, 0.0f, 1.0f) * 100.0f);

    uint8_t flags = 0u;
    if (act->emergency_brake)   { flags |= 0x01u; }
    if (p->nav.dead_reckoning)  { flags |= 0x02u; }
    if (fsm->mode == RAS_MODE_FAULT) { flags |= 0x04u; }
    if (act->reroute_request)   { flags |= 0x08u; }
    frame->flags       = flags;
    frame->battery_mv  = sat_u16(p->battery_v * 1000.0f);

    /* CRC covers everything up to (but not including) the crc field itself. */
    const size_t crc_len = sizeof(telemetry_frame_t) - sizeof(frame->crc);
    frame->crc = crc16_ccitt(frame, crc_len);
    return sizeof(telemetry_frame_t);
}

void event_log_init(event_log_t *log)
{
    memset(log, 0, sizeof(*log));
}

void event_log_add(event_log_t *log, ras_time_ms_t t, ras_mode_t mode,
                   ras_hazard_id_t hz, ras_severity_t sev, float metric)
{
    event_record_t *r = &log->ring[log->head];
    r->t_ms     = t;
    r->mode     = mode;
    r->hazard   = hz;
    r->severity = sev;
    r->metric   = metric;
    r->seq      = log->seq++;

    log->head = (uint16_t)((log->head + 1u) % RAS_EVENT_LOG_DEPTH);
    if (log->count < RAS_EVENT_LOG_DEPTH) {
        log->count++;
    }
}

uint16_t event_log_dump(const event_log_t *log, event_record_t *out, uint16_t max)
{
    const uint16_t n = (log->count < max) ? log->count : max;
    for (uint16_t i = 0u; i < n; i++) {
        /* Walk backwards from the most recently written slot. */
        const uint16_t idx =
            (uint16_t)((log->head + RAS_EVENT_LOG_DEPTH - 1u - i) % RAS_EVENT_LOG_DEPTH);
        out[i] = log->ring[idx];
    }
    return n;
}
