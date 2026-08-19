/**
 * @file    gps_nmea.h
 * @brief   Streaming NMEA-0183 parser for a UART GPS (RMC + GGA sentences).
 *
 * Bytes are pushed in one at a time from the UART drain so the parser never
 * blocks and never needs a line buffer larger than one sentence. A fix is
 * emitted only when a checksum-valid RMC (position, speed, course, validity)
 * has been seen; the most recent GGA contributes satellite count and HDOP.
 */
#ifndef RAS_GPS_NMEA_H
#define RAS_GPS_NMEA_H

#include "ras_types.h"

#include <stdbool.h>
#include <stdint.h>

#define NMEA_MAX_SENTENCE 96u
#define NMEA_MAX_FIELDS   20u

typedef struct {
    char          buf[NMEA_MAX_SENTENCE];
    uint8_t       len;
    bool          in_sentence;
    uint8_t       checksum;          /**< Running XOR of the payload. */
    bool          have_checksum;
    char          cs_hex[2];
    uint8_t       cs_idx;

    ras_gps_fix_t fix;               /**< Latest merged fix. */
    uint8_t       last_sats;
    float         last_hdop;
    float         last_alt;
    bool          fix_ready;         /**< Set when a fresh RMC completes. */
    uint32_t      sentences_ok;
    uint32_t      sentences_bad;
} gps_nmea_t;

void gps_nmea_init(gps_nmea_t *g);

/** Feed one received byte. Returns true when a new fix has just completed. */
bool gps_nmea_push(gps_nmea_t *g, char c, ras_time_ms_t now_ms);

/** Copy out the most recent fix. Returns false if none has completed yet. */
bool gps_nmea_get(const gps_nmea_t *g, ras_gps_fix_t *out);

/* Exposed for unit tests. */
bool  nmea_validate_checksum(const char *sentence, uint8_t len);
float nmea_parse_latlon(const char *field, char hemi);

#endif /* RAS_GPS_NMEA_H */
