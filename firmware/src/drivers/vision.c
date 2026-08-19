#include "drivers/vision.h"
#include "ras_config.h"
#include "util/crc.h"
#include "util/mathutil.h"

#include <string.h>

/* Little-endian readers with an advancing cursor. */
static uint16_t rd_u16(const uint8_t *p, uint8_t *i)
{
    const uint16_t v = (uint16_t)(p[*i] | ((uint16_t)p[*i + 1u] << 8));
    *i = (uint8_t)(*i + 2u);
    return v;
}
static int16_t rd_i16(const uint8_t *p, uint8_t *i)
{
    return (int16_t)rd_u16(p, i);
}
static uint8_t rd_u8(const uint8_t *p, uint8_t *i)
{
    return p[(*i)++];
}

static void decode_lanes(vision_t *v, ras_time_ms_t now)
{
    uint8_t i = 0u;
    ras_lane_t *ln = &v->vision.lane;
    ln->left_offset_m   = (float)rd_i16(v->payload, &i) * 0.001f;   /* mm  */
    ln->right_offset_m  = (float)rd_i16(v->payload, &i) * 0.001f;
    ln->center_offset_m = (float)rd_i16(v->payload, &i) * 0.001f;
    ln->heading_error_m = (float)rd_i16(v->payload, &i) * 0.001f;   /* mrad */
    ln->curvature_1pm   = (float)rd_i16(v->payload, &i) * 1.0e-6f;  /* urad/m */
    const uint8_t dep   = rd_u8(v->payload, &i);
    ln->departure       = (dep == 1u) ? RAS_LANE_DEPART_LEFT :
                          (dep == 2u) ? RAS_LANE_DEPART_RIGHT :
                                        RAS_LANE_DEPART_NONE;
    ln->confidence      = rd_u8(v->payload, &i);
    ln->valid           = (rd_u8(v->payload, &i) != 0u);
    (void)now;
}

static void decode_vehicles(vision_t *v, ras_time_ms_t now)
{
    uint8_t i = 0u;
    uint8_t count = rd_u8(v->payload, &i);
    if (count > RAS_VISION_MAX_VEHICLES) {
        count = RAS_VISION_MAX_VEHICLES;
    }
    v->vision.vehicle_count = count;
    for (uint8_t k = 0u; k < count; k++) {
        ras_vehicle_t *ve = &v->vision.vehicles[k];
        ve->id               = rd_u8(v->payload, &i);
        ve->bearing_rad      = (float)rd_i16(v->payload, &i) * 0.001f;  /* mrad */
        ve->distance_m       = (float)rd_u16(v->payload, &i) * 0.01f;   /* cm   */
        ve->closing_rate_mps = (float)rd_i16(v->payload, &i) * 0.01f;   /* cm/s */
        ve->lateral_offset_m = (float)rd_i16(v->payload, &i) * 0.01f;   /* cm   */
        ve->confidence       = rd_u8(v->payload, &i);
        ve->in_path          = (rd_u8(v->payload, &i) != 0u);
        ve->ttc_s = (ve->closing_rate_mps > 0.05f)
                    ? (ve->distance_m / ve->closing_rate_mps) : RAS_INF_F;
    }
    (void)now;
}

static void decode_crosswalk(vision_t *v, ras_time_ms_t now)
{
    uint8_t i = 0u;
    ras_crosswalk_t *cw = &v->vision.crosswalk;
    cw->present    = (rd_u8(v->payload, &i) != 0u);
    cw->distance_m = (float)rd_u16(v->payload, &i) * 0.01f;   /* cm */
    cw->confidence = rd_u8(v->payload, &i);
    (void)now;
}

static void decode_pedestrian(vision_t *v, ras_time_ms_t now)
{
    uint8_t i = 0u;
    ras_pedestrian_t *pd = &v->vision.pedestrian;
    pd->count              = rd_u8(v->payload, &i);
    pd->nearest_distance_m = (float)rd_u16(v->payload, &i) * 0.01f;  /* cm   */
    pd->bearing_rad        = (float)rd_i16(v->payload, &i) * 0.001f; /* mrad */
    pd->in_path            = (rd_u8(v->payload, &i) != 0u);
    pd->confidence         = rd_u8(v->payload, &i);
    pd->present            = (pd->count > 0u);
    (void)now;
}

void vision_init(vision_t *v)
{
    memset(v, 0, sizeof(*v));
    v->state = VP_SYNC0;
}

static void dispatch(vision_t *v, ras_time_ms_t now)
{
    switch (v->type) {
    case VISION_MSG_LANES:     decode_lanes(v, now);      break;
    case VISION_MSG_VEHICLES:  decode_vehicles(v, now);   break;
    case VISION_MSG_CROSSWALK: decode_crosswalk(v, now);  break;
    case VISION_MSG_PED:       decode_pedestrian(v, now); break;
    default: return;
    }
    v->vision.frame_id++;
    v->vision.t_ms  = now;
    v->vision.valid = true;
}

bool vision_push(vision_t *v, uint8_t byte, ras_time_ms_t now_ms)
{
    bool completed = false;

    switch (v->state) {
    case VP_SYNC0:
        if (byte == VISION_SYNC0) { v->state = VP_SYNC1; }
        break;

    case VP_SYNC1:
        v->state = (byte == VISION_SYNC1) ? VP_TYPE : VP_SYNC0;
        break;

    case VP_TYPE:
        v->type  = byte;
        v->state = VP_LEN;
        break;

    case VP_LEN:
        v->len = byte;
        v->idx = 0u;
        if (v->len > VISION_MAX_PAYLOAD) {
            v->frames_bad++;             /* implausible length: resync */
            v->state = VP_SYNC0;
        } else {
            v->state = (v->len == 0u) ? VP_CRC_LO : VP_PAYLOAD;
        }
        break;

    case VP_PAYLOAD:
        v->payload[v->idx++] = byte;
        if (v->idx >= v->len) {
            v->state = VP_CRC_LO;
        }
        break;

    case VP_CRC_LO:
        v->crc_rx = byte;
        v->state  = VP_CRC_HI;
        break;

    case VP_CRC_HI:
        v->crc_rx |= (uint16_t)((uint16_t)byte << 8);
        {
            /* CRC covers {type, len, payload}. */
            uint16_t crc = crc16_ccitt_update(CRC16_CCITT_INIT, v->type);
            crc = crc16_ccitt_update(crc, v->len);
            for (uint8_t k = 0u; k < v->len; k++) {
                crc = crc16_ccitt_update(crc, v->payload[k]);
            }
            if (crc == v->crc_rx) {
                v->frames_ok++;
                dispatch(v, now_ms);
                completed = true;
            } else {
                v->frames_bad++;
            }
        }
        v->state = VP_SYNC0;
        break;

    default:
        v->state = VP_SYNC0;
        break;
    }
    return completed;
}

void vision_get(vision_t *v, ras_vision_t *out, ras_time_ms_t now_ms)
{
    if (v->vision.valid &&
        ras_elapsed(now_ms, v->vision.t_ms) > RAS_VISION_STALE_MS) {
        v->vision.valid = false;         /* stream went quiet */
    }
    *out = v->vision;
}

const ras_vehicle_t *vision_nearest_in_path(const ras_vision_t *vis)
{
    const ras_vehicle_t *best = NULL;
    float best_d = RAS_INF_F;
    for (uint8_t k = 0u; k < vis->vehicle_count; k++) {
        const ras_vehicle_t *ve = &vis->vehicles[k];
        if (ve->in_path && ve->confidence >= RAS_FCW_MIN_CONFIDENCE &&
            ve->distance_m < best_d) {
            best_d = ve->distance_m;
            best   = ve;
        }
    }
    return best;
}
