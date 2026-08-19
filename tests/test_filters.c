/* Unit tests for the signal-conditioning blocks and CRC. */
#include "util/crc.h"
#include "util/filters.h"
#include "util/mathutil.h"
#include "util/ring_buffer.h"
#include "test_framework.h"

TF_INIT();

static void test_lpf_dc_gain(void)
{
    lpf1_t f; lpf1_init(&f, 5.0f, 0.001f);
    float y = 0.0f;
    for (int i = 0; i < 2000; i++) { y = lpf1_update(&f, 3.0f); }
    CHECK_NEAR(y, 3.0f, 0.01f);            /* unity DC gain */
}

static void test_slew_limits(void)
{
    slew_t s; slew_init(&s, 0.0f, 1.0f, 0.1f);   /* 0.1 per step */
    CHECK_NEAR(slew_update(&s, 1.0f), 0.1f, 1e-6f);
    CHECK_NEAR(slew_update(&s, 1.0f), 0.2f, 1e-6f);
    for (int i = 0; i < 20; i++) { slew_update(&s, 1.0f); }
    CHECK_NEAR(s.value, 1.0f, 1e-6f);      /* eventually reaches target */
}

static void test_median_rejects_spike(void)
{
    median_t m; median_init(&m, 5);
    median_update(&m, 1.0f); median_update(&m, 1.0f);
    median_update(&m, 1.0f); median_update(&m, 1.0f);
    const float out = median_update(&m, 100.0f);   /* lone spike */
    CHECK_NEAR(out, 1.0f, 1e-6f);
}

static void test_hysteresis(void)
{
    hysteresis_t h; hysteresis_init(&h, 2.0f, 1.0f);
    CHECK(!hysteresis_update(&h, 1.5f));   /* below on-threshold */
    CHECK(hysteresis_update(&h, 2.5f));    /* latches */
    CHECK(hysteresis_update(&h, 1.5f));    /* still latched (above off) */
    CHECK(!hysteresis_update(&h, 0.5f));   /* releases */
}

static void test_wrap_pi(void)
{
    CHECK_NEAR(ras_wrap_pi(3.5f), 3.5f - RAS_TWO_PI, 1e-5f);
    CHECK_NEAR(ras_wrap_pi(-3.5f), -3.5f + RAS_TWO_PI, 1e-5f);
    CHECK_NEAR(ras_wrap_pi(0.0f), 0.0f, 1e-6f);
}

static void test_crc_known_vector(void)
{
    /* CRC-16/CCITT-FALSE of "123456789" is 0x29B1. */
    CHECK(crc16_ccitt("123456789", 9) == 0x29B1u);
}

static void test_ring_buffer(void)
{
    uint8_t store[8];
    ring_buffer_t rb; CHECK(rb_init(&rb, store, 8));
    CHECK(!rb_init(&rb, store, 7));        /* non-power-of-two rejected */
    for (uint8_t i = 0; i < 7; i++) { CHECK(rb_put(&rb, i)); }
    CHECK(rb_full(&rb));                    /* capacity-1 usable */
    CHECK(!rb_put(&rb, 99));                /* overrun tracked */
    CHECK(rb.overruns == 1u);
    uint8_t v;
    for (uint8_t i = 0; i < 7; i++) { CHECK(rb_get(&rb, &v) && v == i); }
    CHECK(rb_empty(&rb));
}

int main(void)
{
    printf("test_filters / util:\n");
    RUN_TEST(test_lpf_dc_gain);
    RUN_TEST(test_slew_limits);
    RUN_TEST(test_median_rejects_spike);
    RUN_TEST(test_hysteresis);
    RUN_TEST(test_wrap_pi);
    RUN_TEST(test_crc_known_vector);
    RUN_TEST(test_ring_buffer);
    TF_SUMMARY();
}
