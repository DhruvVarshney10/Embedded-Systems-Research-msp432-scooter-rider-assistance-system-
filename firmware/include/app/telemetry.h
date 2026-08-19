/**
 * @file    telemetry.h
 * @brief   Binary telemetry framing and an in-RAM event black box.
 *
 * Telemetry frames are fixed-layout, little-endian, CRC-16 protected, and
 * emitted over the telemetry UART at RAS_TASK_TELEMETRY_HZ. The event log is a
 * bounded ring of the most recent mode transitions and hazard latches, kept in
 * RAM so a post-incident read-out is possible without an SD card.
 */
#ifndef RAS_TELEMETRY_H
#define RAS_TELEMETRY_H

#include "app/hazard_fsm.h"
#include "ras_config.h"
#include "ras_types.h"

#include <stddef.h>
#include <stdint.h>

/* Wire frame; packed and endian-defined so a host decoder is trivial. */
typedef struct __attribute__((packed)) {
    uint16_t magic;         /**< RAS_TELEMETRY_MAGIC */
    uint8_t  version;
    uint8_t  mode;          /**< ras_mode_t */
    uint32_t t_ms;
    int16_t  roll_cdeg;     /**< centi-degrees */
    int16_t  pitch_cdeg;
    int16_t  yaw_cdeg;
    int16_t  long_acc_mg;   /**< milli-g */
    int16_t  lat_acc_mg;
    int16_t  vert_acc_mg;
    uint16_t speed_cms;     /**< cm/s */
    uint16_t obstacle_cm;   /**< distance, cm */
    int16_t  ttc_cs;        /**< centi-seconds, -1 = infinite */
    uint16_t active_mask;
    uint8_t  dominant;      /**< ras_hazard_id_t */
    uint8_t  brake_pct;
    uint8_t  throttle_pct;
    uint8_t  flags;         /**< bit0 estop, bit1 dead-reckoning, bit2 fault */
    uint16_t battery_mv;
    uint16_t crc;           /**< CRC-16/CCITT over all preceding bytes */
} telemetry_frame_t;

typedef struct {
    ras_time_ms_t   t_ms;
    ras_mode_t      mode;
    ras_hazard_id_t hazard;
    ras_severity_t  severity;
    float           metric;
    uint32_t        seq;
} event_record_t;

typedef struct {
    event_record_t ring[RAS_EVENT_LOG_DEPTH];
    uint16_t       head;
    uint16_t       count;
    uint32_t       seq;
} event_log_t;

/** Serialise the current state into @p frame. Returns bytes written. */
size_t telemetry_build(telemetry_frame_t *frame, const ras_perception_t *p,
                       const hazard_fsm_t *fsm, const ras_action_t *act);

void   event_log_init(event_log_t *log);
void   event_log_add(event_log_t *log, ras_time_ms_t t, ras_mode_t mode,
                     ras_hazard_id_t hz, ras_severity_t sev, float metric);
/** Copy the newest @p max records, newest first. Returns the number copied. */
uint16_t event_log_dump(const event_log_t *log, event_record_t *out, uint16_t max);

#endif /* RAS_TELEMETRY_H */
