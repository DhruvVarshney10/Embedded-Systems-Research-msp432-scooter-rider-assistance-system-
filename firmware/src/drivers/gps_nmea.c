#include "drivers/gps_nmea.h"
#include "ras_config.h"
#include "util/mathutil.h"

#include <string.h>

static uint8_t hex_val(char c)
{
    if (c >= '0' && c <= '9') { return (uint8_t)(c - '0'); }
    if (c >= 'A' && c <= 'F') { return (uint8_t)(c - 'A' + 10); }
    if (c >= 'a' && c <= 'f') { return (uint8_t)(c - 'a' + 10); }
    return 0xFFu;
}

/* Minimal strtod-free float parse: handles [-]ddd.ddd, enough for NMEA. */
static float parse_float(const char *s)
{
    float sign = 1.0f;
    if (*s == '-') { sign = -1.0f; s++; }
    else if (*s == '+') { s++; }

    float whole = 0.0f;
    while (*s >= '0' && *s <= '9') {
        whole = whole * 10.0f + (float)(*s - '0');
        s++;
    }
    float frac = 0.0f, scale = 0.1f;
    if (*s == '.') {
        s++;
        while (*s >= '0' && *s <= '9') {
            frac  += (float)(*s - '0') * scale;
            scale *= 0.1f;
            s++;
        }
    }
    return sign * (whole + frac);
}

static uint32_t parse_uint(const char *s)
{
    uint32_t v = 0u;
    while (*s >= '0' && *s <= '9') {
        v = v * 10u + (uint32_t)(*s - '0');
        s++;
    }
    return v;
}

float nmea_parse_latlon(const char *field, char hemi)
{
    /* NMEA packs lat as ddmm.mmmm and lon as dddmm.mmmm. */
    if (field[0] == '\0') {
        return 0.0f;
    }
    const float raw = parse_float(field);
    const int   deg = (int)(raw / 100.0f);
    const float min = raw - (float)deg * 100.0f;
    float dec = (float)deg + min / 60.0f;
    if (hemi == 'S' || hemi == 'W') {
        dec = -dec;
    }
    return dec;
}

bool nmea_validate_checksum(const char *sentence, uint8_t len)
{
    /* sentence excludes the leading '$'; find '*' then compare the two hex. */
    uint8_t cs = 0u;
    uint8_t i  = 0u;
    for (i = 0u; i < len; i++) {
        if (sentence[i] == '*') {
            break;
        }
        cs ^= (uint8_t)sentence[i];
    }
    if (i + 2u >= len) {
        return false;
    }
    const uint8_t hi = hex_val(sentence[i + 1u]);
    const uint8_t lo = hex_val(sentence[i + 2u]);
    if (hi == 0xFFu || lo == 0xFFu) {
        return false;
    }
    return cs == (uint8_t)((hi << 4) | lo);
}

void gps_nmea_init(gps_nmea_t *g)
{
    memset(g, 0, sizeof(*g));
    g->last_hdop = 99.9f;
}

static uint8_t split_fields(char *s, char *fields[], uint8_t max)
{
    uint8_t n = 0u;
    fields[n++] = s;
    for (char *p = s; *p != '\0' && n < max; p++) {
        if (*p == ',' || *p == '*') {
            *p = '\0';
            fields[n++] = p + 1;
        }
    }
    return n;
}

static void handle_rmc(gps_nmea_t *g, char *fields[], uint8_t nf,
                       ras_time_ms_t now_ms)
{
    if (nf < 10u) {
        return;
    }
    ras_gps_fix_t *f = &g->fix;
    f->utc_hhmmss = parse_uint(fields[1]);
    const bool valid = (fields[2][0] == 'A');

    if (valid) {
        f->lat_deg    = (double)nmea_parse_latlon(fields[3], fields[4][0]);
        f->lon_deg    = (double)nmea_parse_latlon(fields[5], fields[6][0]);
        f->speed_mps  = parse_float(fields[7]) * 0.514444f;   /* knots -> m/s */
        f->course_deg = parse_float(fields[8]);
        f->hdop       = g->last_hdop;
        f->sats       = g->last_sats;
        f->alt_m      = g->last_alt;
    }
    f->fix_valid = valid;
    f->t_ms      = now_ms;
    g->fix_ready = true;
}

static void handle_gga(gps_nmea_t *g, char *fields[], uint8_t nf)
{
    if (nf < 10u) {
        return;
    }
    g->last_sats = (uint8_t)parse_uint(fields[7]);
    g->last_hdop = parse_float(fields[8]);
    g->last_alt  = parse_float(fields[9]);
}

static void process_sentence(gps_nmea_t *g, ras_time_ms_t now_ms)
{
    if (!nmea_validate_checksum(g->buf, g->len)) {
        g->sentences_bad++;
        return;
    }
    g->sentences_ok++;

    char work[NMEA_MAX_SENTENCE];
    memcpy(work, g->buf, g->len);
    work[g->len] = '\0';

    char *fields[NMEA_MAX_FIELDS];
    const uint8_t nf = split_fields(work, fields, NMEA_MAX_FIELDS);

    /* Talker id is 2 chars; match on the 3-char sentence type. */
    const char *type = &fields[0][2];
    if (strncmp(type, "RMC", 3) == 0) {
        handle_rmc(g, fields, nf, now_ms);
    } else if (strncmp(type, "GGA", 3) == 0) {
        handle_gga(g, fields, nf);
    }
}

bool gps_nmea_push(gps_nmea_t *g, char c, ras_time_ms_t now_ms)
{
    g->fix_ready = false;

    if (c == '$') {
        g->in_sentence = true;
        g->len         = 0u;
        return false;
    }
    if (!g->in_sentence) {
        return false;
    }
    if (c == '\r' || c == '\n') {
        if (g->len > 0u) {
            process_sentence(g, now_ms);
        }
        g->in_sentence = false;
        return g->fix_ready;
    }
    if (g->len < (NMEA_MAX_SENTENCE - 1u)) {
        g->buf[g->len++] = c;
    } else {
        g->in_sentence = false;             /* overrun: drop the sentence */
        g->sentences_bad++;
    }
    return false;
}

bool gps_nmea_get(const gps_nmea_t *g, ras_gps_fix_t *out)
{
    if (g->sentences_ok == 0u) {
        return false;
    }
    *out = g->fix;
    return true;
}
