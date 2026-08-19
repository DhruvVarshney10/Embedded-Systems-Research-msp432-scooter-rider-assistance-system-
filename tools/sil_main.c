/**
 * @file    sil_main.c
 * @brief   Software-in-the-loop harness: runs the real firmware against a
 *          scripted scenario on the host, printing the mode timeline and a
 *          decoded telemetry summary.
 *
 * It drives the same rider_system_t and scheduler the target uses, but feeds
 * synthetic IMU / GPS / ultrasonic inputs through the host HAL's injection
 * hooks. This is how the perception -> decision -> actuation chain is exercised
 * end to end without hardware, and it is the same path the CI SIL test uses.
 *
 * Build:  make sil    ->  build/sil
 * Run:    build/sil [scenario]
 */
#include "app/rider_system.h"
#include "hal/hal.h"
#include "hal/hal_sim.h"
#include "sim/imu_model.h"
#include "drivers/vision.h"
#include "util/crc.h"

#include <math.h>
#include <stdio.h>
#include <string.h>

/* The IMU register model is shared with the unit tests. */
static imu_model_t g_imu_model;

static hal_i2c_status_t imu_i2c(uint8_t addr, const uint8_t *w, size_t wlen,
                                uint8_t *r, size_t rlen)
{
    return imu_model_i2c(&g_imu_model, addr, w, wlen, r, rlen);
}

/* One scripted physical situation. */
typedef struct {
    const char *name;
    float       long_a, lat_a, vert_a;   /* linear accel, m/s^2 (body) */
    float       yaw_rate;                /* rad/s */
    float       speed;                   /* m/s, reported via GPS */
    float       obstacle_m;              /* <0 => no obstacle */
    /* Vision co-processor inputs (<0 / 0 => absent). */
    float       vehicle_m;               /* in-path vehicle distance, <0 none  */
    float       vehicle_closing;         /* m/s                                */
    float       lane_offset_m;           /* lateral drift from centre (+right) */
    int         lane_departure;          /* 0 none, 1 left, 2 right            */
    float       ped_m;                   /* in-path pedestrian distance, <0 none*/
    float       crosswalk_m;             /* crosswalk distance, <0 none        */
    float       duration_s;
} phase_t;

static void inject_gps(float speed_mps, float course_deg, double lat, double lon,
                       uint32_t t)
{
    /* Build a minimal valid RMC+GGA pair with correct checksums. */
    char rmc[96], gga[96], line[96];
    const int latd = (int)lat, lond = (int)lon;
    const double latm = (lat - latd) * 60.0, lonm = (lon - lond) * 60.0;
    snprintf(rmc, sizeof(rmc),
             "GPRMC,%06u.00,A,%02d%07.4f,N,%03d%07.4f,E,%.2f,%.1f,010125,,,A",
             t % 1000000u, latd, latm, lond, lonm, speed_mps / 0.514444f, course_deg);
    snprintf(gga, sizeof(gga),
             "GPGGA,%06u.00,%02d%07.4f,N,%03d%07.4f,E,1,08,0.9,10.0,M,0.0,M,,",
             t % 1000000u, latd, latm, lond, lonm);

    uint8_t cs;
    const char *bodies[2] = { rmc, gga };
    for (int b = 0; b < 2; b++) {
        cs = 0u;
        for (const char *p = bodies[b]; *p; p++) { cs ^= (uint8_t)*p; }
        snprintf(line, sizeof(line), "$%s*%02X\r\n", bodies[b], cs);
        hal_sim_uart_inject(HAL_UART_GPS, line);
    }
}

static void vision_frame(uint8_t type, const uint8_t *payload, uint8_t len)
{
    uint8_t f[128]; uint8_t n = 0u;
    f[n++] = VISION_SYNC0; f[n++] = VISION_SYNC1; f[n++] = type; f[n++] = len;
    for (uint8_t i = 0u; i < len; i++) { f[n++] = payload[i]; }
    uint16_t crc = crc16_ccitt_update(CRC16_CCITT_INIT, type);
    crc = crc16_ccitt_update(crc, len);
    for (uint8_t i = 0u; i < len; i++) { crc = crc16_ccitt_update(crc, payload[i]); }
    f[n++] = (uint8_t)(crc & 0xFFu); f[n++] = (uint8_t)(crc >> 8);
    hal_sim_uart_inject_n(HAL_UART_VISION, f, n);   /* binary-safe */
}

static void put_i16(uint8_t *p, uint8_t *i, int v)
{ p[(*i)++] = (uint8_t)(v & 0xFF); p[(*i)++] = (uint8_t)((v >> 8) & 0xFF); }
static void put_u16(uint8_t *p, uint8_t *i, unsigned v)
{ p[(*i)++] = (uint8_t)(v & 0xFF); p[(*i)++] = (uint8_t)((v >> 8) & 0xFF); }

static void emit_vision(const phase_t *p)
{
    /* Vehicles */
    uint8_t vp[64]; uint8_t i = 0u;
    vp[i++] = (p->vehicle_m > 0.0f) ? 1u : 0u;
    if (p->vehicle_m > 0.0f) {
        vp[i++] = 1u; put_i16(vp, &i, 0);
        put_u16(vp, &i, (unsigned)(p->vehicle_m * 100.0f));
        put_i16(vp, &i, (int)(p->vehicle_closing * 100.0f));
        put_i16(vp, &i, 0); vp[i++] = 90u; vp[i++] = 1u;
    }
    vision_frame(VISION_MSG_VEHICLES, vp, i);

    /* Lanes */
    uint8_t lp[16]; uint8_t j = 0u;
    put_i16(lp, &j, 900); put_i16(lp, &j, 900);
    put_i16(lp, &j, (int)(p->lane_offset_m * 1000.0f));
    put_i16(lp, &j, 0); put_i16(lp, &j, 0);
    lp[j++] = (uint8_t)p->lane_departure; lp[j++] = 85u; lp[j++] = 1u;
    vision_frame(VISION_MSG_LANES, lp, j);

    /* Crosswalk */
    uint8_t cp[4]; uint8_t k = 0u;
    cp[k++] = (p->crosswalk_m > 0.0f) ? 1u : 0u;
    put_u16(cp, &k, (unsigned)((p->crosswalk_m > 0.0f ? p->crosswalk_m : 0.0f) * 100.0f));
    cp[k++] = 85u;
    vision_frame(VISION_MSG_CROSSWALK, cp, k);

    /* Pedestrian */
    uint8_t pp[8]; uint8_t m = 0u;
    pp[m++] = (p->ped_m > 0.0f) ? 1u : 0u;
    put_u16(pp, &m, (unsigned)((p->ped_m > 0.0f ? p->ped_m : 0.0f) * 100.0f));
    put_i16(pp, &m, 0); pp[m++] = 1u; pp[m++] = 90u;
    vision_frame(VISION_MSG_PED, pp, m);
}

int main(int argc, char **argv)
{
    (void)argc; (void)argv;

    imu_model_init(&g_imu_model);
    hal_sim_set_i2c_hook(imu_i2c);
    hal_sim_set_adc(HAL_ADC_BATTERY, 4.0f);   /* 12 V via /3 divider */
    hal_sim_set_adc(HAL_ADC_THROTTLE, 1.65f); /* half throttle */

    /* Leave the IMU stationary and level for POST calibration. */
    imu_model_set_motion(&g_imu_model, 0, 0, 0, 0, 0, 0);

    static rider_system_t sys;
    const bool armed = rider_system_init(&sys);
    rider_system_setup_tasks(&sys);
    printf("SIL: POST %s, armed=%d\n", health_post_name(sys.health.post), (int)armed);

    const phase_t script[] = {
        /* name             lon   lat  vert  yaw   spd  obst  veh  vclos loff dep  ped  xwalk  dur */
        { "cruise",         0.5f,  0.0f, 0.0f, 0.00f, 8.0f, -1,  -1,  0.0f, 0.0f, 0, -1,  -1,  2.0f },
        { "vehicle-ahead",  0.0f,  0.0f, 0.0f, 0.00f, 9.0f, -1,  3.0f, 4.0f, 0.0f, 0, -1,  -1,  1.5f },
        { "lane-drift",     0.2f,  0.0f, 0.0f, 0.00f, 9.0f, -1,  -1,  0.0f, 0.9f, 2, -1,  -1,  1.5f },
        { "crosswalk",      0.0f,  0.0f, 0.0f, 0.00f, 6.0f, -1,  -1,  0.0f, 0.0f, 0, -1,  2.5f, 1.5f },
        { "pedestrian",     0.0f,  0.0f, 0.0f, 0.00f, 6.0f, -1,  -1,  0.0f, 0.0f, 0, 3.0f, -1,  1.5f },
        { "sharp-left",     0.0f, -7.0f, 0.0f, 1.40f, 8.0f, -1,  -1,  0.0f, 0.0f, 0, -1,  -1,  1.5f },
        { "rough-road",     0.0f,  0.0f,14.0f, 0.00f, 7.0f, -1,  -1,  0.0f, 0.0f, 0, -1,  -1,  1.0f },
        { "obstacle-close", 0.0f,  0.0f, 0.0f, 0.00f, 6.0f, 0.40f,-1,  0.0f, 0.0f, 0, -1,  -1,  1.5f },
        { "hard-stop",     -7.0f,  0.0f, 0.0f, 0.00f, 3.0f, -1,  -1,  0.0f, 0.0f, 0, -1,  -1,  1.5f },
        { "recover-cruise", 0.4f,  0.0f, 0.0f, 0.00f, 5.0f, -1,  -1,  0.0f, 0.0f, 0, -1,  -1,  2.0f },
    };

    double lat = 12.9716, lon = 77.5946;
    ras_mode_t last = RAS_MODE_INIT;
    uint32_t gps_accum = 0u;

    for (size_t ph = 0; ph < sizeof(script) / sizeof(script[0]); ph++) {
        const phase_t *p = &script[ph];
        printf("\n=== phase: %-14s v=%.1f obst=%.2f veh=%.1f ped=%.1f xwalk=%.1f lane=%.2f ===\n",
               p->name, p->speed, p->obstacle_m, p->vehicle_m, p->ped_m,
               p->crosswalk_m, p->lane_offset_m);

        const uint32_t ticks = (uint32_t)(p->duration_s * 1000.0f);
        for (uint32_t ms = 0u; ms < ticks; ms++) {
            /* Feed the IMU model the commanded specific force (gravity + linear). */
            imu_model_set_motion(&g_imu_model,
                                 p->long_a, p->lat_a, p->vert_a,
                                 0.0f, 0.0f, p->yaw_rate);

            if (p->obstacle_m > 0.0f) {
                const float c = 331.3f + 0.606f * 20.0f;
                const uint32_t echo = (uint32_t)(p->obstacle_m / c * 2.0f * 1e6f);
                hal_sim_set_echo_us(echo);
            } else {
                hal_sim_set_echo_us(0u);
            }

            /* Vision co-processor at 10 Hz. */
            if ((ms % 100u) == 0u) {
                emit_vision(p);
            }
            /* GPS at 5 Hz. */
            if (++gps_accum >= 200u) {
                gps_accum = 0u;
                lon += (double)p->speed * 0.2 / 111320.0;
                inject_gps(p->speed, 90.0f, lat, lon, hal_millis());
            }

            scheduler_tick(&sys.sched);
            scheduler_run(&sys.sched);
            hal_sim_advance_ms(1u);

            if (sys.fsm.mode != last) {
                printf("  [t=%6u ms] mode -> %-9s  hazard=%-14s brake=%.2f throttle=%.2f steer=%+.2f estop=%d\n",
                       hal_millis(), ras_mode_name(sys.fsm.mode),
                       ras_hazard_name(sys.fsm.dominant),
                       sys.action.brake_demand, sys.action.throttle_limit,
                       sys.action.steer_assist,
                       (int)sys.action.emergency_brake);
                last = sys.fsm.mode;
            }
        }
    }

    printf("\nSIL complete: %u control cycles, %u events logged\n",
           sys.loop_count, sys.events.count);
    printf("Final mode: %s (active mask 0x%x)\n",
           ras_mode_name(sys.fsm.mode), sys.fsm.active_mask);
    return 0;
}
