/* Unit tests for the NMEA parser. */
#include "drivers/gps_nmea.h"
#include "test_framework.h"

#include <string.h>

TF_INIT();

static bool feed(gps_nmea_t *g, const char *s)
{
    bool got = false;
    for (const char *p = s; *p; p++) {
        got |= gps_nmea_push(g, *p, 1000u);
    }
    return got;
}

static void test_checksum(void)
{
    const char *body = "GPRMC,123519,A,4807.038,N,01131.000,E,022.4,084.4,230394,,,A*7C";
    /* strip the leading none; nmea_validate_checksum expects payload w/o '$' */
    CHECK(nmea_validate_checksum(body, (uint8_t)strlen(body)));
    const char *bad = "GPRMC,123519,A,4807.038,N,01131.000,E,022.4,084.4,230394,,,A*00";
    CHECK(!nmea_validate_checksum(bad, (uint8_t)strlen(bad)));
}

static void test_latlon(void)
{
    /* 4807.038 N -> 48 + 7.038/60 = 48.1173 deg */
    CHECK_NEAR(nmea_parse_latlon("4807.038", 'N'), 48.1173f, 1e-3f);
    CHECK_NEAR(nmea_parse_latlon("01131.000", 'W'), -11.5167f, 1e-3f);
}

static void test_rmc_fix(void)
{
    gps_nmea_t g; gps_nmea_init(&g);
    feed(&g, "$GPGGA,123519,4807.038,N,01131.000,E,1,08,0.9,545.4,M,46.9,M,,*47\r\n");
    const bool got = feed(&g,
        "$GPRMC,123519,A,4807.038,N,01131.000,E,022.4,084.4,230394,,,A*7C\r\n");
    CHECK(got);
    ras_gps_fix_t fix;
    CHECK(gps_nmea_get(&g, &fix));
    CHECK(fix.fix_valid);
    CHECK_NEAR(fix.lat_deg, 48.1173, 1e-3);
    CHECK_NEAR(fix.speed_mps, 22.4f * 0.514444f, 0.1f);
    CHECK(fix.sats == 8u);
    CHECK_NEAR(fix.hdop, 0.9f, 1e-2f);
}

static void test_invalid_fix_ignored(void)
{
    gps_nmea_t g; gps_nmea_init(&g);
    /* 'V' = void; parser should mark the fix invalid. */
    feed(&g, "$GPRMC,123519,V,,,,,,,230394,,,N*51\r\n");
    ras_gps_fix_t fix;
    if (gps_nmea_get(&g, &fix)) {
        CHECK(!fix.fix_valid);
    }
}

int main(void)
{
    printf("test_gps:\n");
    RUN_TEST(test_checksum);
    RUN_TEST(test_latlon);
    RUN_TEST(test_rmc_fix);
    RUN_TEST(test_invalid_fix_ignored);
    TF_SUMMARY();
}
