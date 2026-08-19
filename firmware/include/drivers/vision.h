/**
 * @file    vision.h
 * @brief   Parser for the forward-camera ADAS co-processor stream.
 *
 * Vehicle, lane, crosswalk, and pedestrian detection are performed off-MCU by a
 * vision module (OpenMV / Pixy-class camera running the detector network). That
 * module streams compact, CRC-protected binary frames to the MSP432 over UART;
 * this driver reassembles them one byte at a time (so it never blocks the
 * control loop) and merges them into a single consolidated ras_vision_t.
 *
 * Wire frame (little-endian):
 *   0xAF 0x5A  type  len   payload[len]   crc16_lo crc16_hi
 * where crc16 is CRC-16/CCITT over {type, len, payload}. Frame types:
 *   0x01 LANES       0x02 VEHICLES   0x03 CROSSWALK   0x04 PEDESTRIAN
 * The payload layouts are documented in docs/VISION_PROTOCOL.md and decoded in
 * vision.c.
 */
#ifndef RAS_VISION_H
#define RAS_VISION_H

#include "ras_types.h"

#include <stdbool.h>
#include <stdint.h>

#define VISION_SYNC0        0xAFu
#define VISION_SYNC1        0x5Au
#define VISION_MSG_LANES     0x01u
#define VISION_MSG_VEHICLES  0x02u
#define VISION_MSG_CROSSWALK 0x03u
#define VISION_MSG_PED       0x04u
#define VISION_MAX_PAYLOAD   96u

typedef enum {
    VP_SYNC0 = 0,
    VP_SYNC1,
    VP_TYPE,
    VP_LEN,
    VP_PAYLOAD,
    VP_CRC_LO,
    VP_CRC_HI
} vision_parse_state_t;

typedef struct {
    vision_parse_state_t state;
    uint8_t  type;
    uint8_t  len;
    uint8_t  idx;
    uint8_t  payload[VISION_MAX_PAYLOAD];
    uint16_t crc_rx;

    ras_vision_t vision;         /**< Consolidated, most-recent snapshot. */
    uint32_t frames_ok;
    uint32_t frames_bad;
} vision_t;

void vision_init(vision_t *v);

/** Feed one received byte. Returns true when a full, valid frame completed. */
bool vision_push(vision_t *v, uint8_t byte, ras_time_ms_t now_ms);

/** Copy out the consolidated snapshot; marks it invalid if the stream is stale. */
void vision_get(vision_t *v, ras_vision_t *out, ras_time_ms_t now_ms);

/** Recompute per-vehicle TTC and pick the nearest in-path vehicle (or NULL). */
const ras_vehicle_t *vision_nearest_in_path(const ras_vision_t *vis);

#endif /* RAS_VISION_H */
