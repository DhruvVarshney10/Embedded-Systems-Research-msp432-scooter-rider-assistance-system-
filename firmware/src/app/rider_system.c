#include "app/rider_system.h"
#include "hal/hal.h"
#include "ras_config.h"
#include "util/log.h"
#include "util/mathutil.h"

#include <stddef.h>

/* Battery divider: a 3:1 resistor divider onto a 3.3 V, 14-bit ADC. */
#define BATTERY_DIVIDER 3.0f

static void indicators_apply(ras_alert_t alert, ras_time_ms_t now);

/* ------------------------------------------------------------------ */
/* Time source shared with the scheduler / logger                     */
/* ------------------------------------------------------------------ */
static uint32_t now_us_source(void) { return hal_micros(); }
static uint32_t now_ms_source(void) { return hal_millis(); }

static void telemetry_sink(const char *data, size_t len)
{
    hal_uart_write(HAL_UART_TELEMETRY, (const uint8_t *)data, (uint16_t)len);
}

/* ------------------------------------------------------------------ */
/* Tasks                                                               */
/* ------------------------------------------------------------------ */

void task_imu(void *ctx)
{
    rider_system_t *sys = (rider_system_t *)ctx;
    ras_imu_sample_t imu;
    if (mpu6050_read(&sys->imu, &imu)) {
        perception_on_imu(&sys->perception, &imu, &sys->snap);
    }
}

void task_range(void *ctx)
{
    rider_system_t *sys = (rider_system_t *)ctx;
    const ras_time_ms_t now = hal_millis();

    ras_range_meas_t meas;
    if (ultrasonic_read(&sys->ultra, &meas, now)) {
        perception_on_range(&sys->perception, &meas, now);
    } else {
        /* Still run the time update so TTC keeps decaying between echoes. */
        range_kf_predict(&sys->perception.range, now);
    }
    ultrasonic_trigger(&sys->ultra, now);
}

void task_nav(void *ctx)
{
    rider_system_t *sys = (rider_system_t *)ctx;

    /* Drain the GPS UART and parse whatever whole sentences have arrived. */
    uint8_t byte;
    const ras_time_ms_t now = hal_millis();
    while (hal_uart_read(HAL_UART_GPS, &byte, 1u) == 1u) {
        if (gps_nmea_push(&sys->gps, (char)byte, now)) {
            ras_gps_fix_t fix;
            if (gps_nmea_get(&sys->gps, &fix) && fix.fix_valid) {
                perception_on_gps(&sys->perception, &fix);
            }
        }
    }
}

void task_vision(void *ctx)
{
    rider_system_t *sys = (rider_system_t *)ctx;
    const ras_time_ms_t now = hal_millis();

    /* Drain the vision co-processor UART and feed every byte to the framed
     * parser; completed frames update the consolidated detection snapshot. */
    uint8_t buf[64];
    uint16_t n;
    do {
        n = hal_uart_read(HAL_UART_VISION, buf, sizeof(buf));
        for (uint16_t i = 0u; i < n; i++) {
            perception_on_vision_byte(&sys->perception, buf[i], now);
        }
    } while (n == sizeof(buf));
}

void task_control(void *ctx)
{
    rider_system_t *sys = (rider_system_t *)ctx;
    const ras_time_ms_t now = hal_millis();

    /* Sample the rider's throttle command and battery. */
    sys->rider_throttle = ras_clampf(hal_adc_read_volts(HAL_ADC_THROTTLE) / 3.3f,
                                     0.0f, 1.0f);
    sys->battery_v = hal_adc_read_volts(HAL_ADC_BATTERY) * BATTERY_DIVIDER;

    perception_snapshot(&sys->perception, &sys->snap, sys->battery_v, now);

    if (!sys->armed) {
        /* Not armed: hold everything safe, do not run the hazard logic. */
        sys->snap.sensors_ok = false;
    }

    hazard_fsm_step(&sys->fsm, &sys->snap, RAS_DT_CONTROL, &sys->action);

    /* Close the loop to the actuators. */
    motor_apply(&sys->motor, sys->rider_throttle, &sys->action, now);
    indicators_apply(sys->action.alert, now);

    /* Record mode edges and any critical hazard into the black box. */
    if (sys->fsm.mode != sys->last_logged_mode) {
        event_log_add(&sys->events, now, sys->fsm.mode,
                      sys->fsm.dominant, sys->fsm.dominant_severity,
                      sys->fsm.det[sys->fsm.dominant].metric);
        LOG_I("mode %s -> %s (hazard %s)",
              ras_mode_name(sys->last_logged_mode),
              ras_mode_name(sys->fsm.mode),
              ras_hazard_name(sys->fsm.dominant));
        sys->last_logged_mode = sys->fsm.mode;
    }

    sys->loop_count++;
}

void task_telemetry(void *ctx)
{
    rider_system_t *sys = (rider_system_t *)ctx;
    telemetry_frame_t frame;
    const size_t n = telemetry_build(&frame, &sys->snap, &sys->fsm, &sys->action);
    hal_uart_write(HAL_UART_TELEMETRY, (const uint8_t *)&frame, (uint16_t)n);
}

void task_health(void *ctx)
{
    rider_system_t *sys = (rider_system_t *)ctx;
    const ras_time_ms_t now = hal_millis();

    const bool imu_fresh =
        ras_elapsed(now, sys->perception.last_imu_ms) < RAS_SENSOR_TIMEOUT_MS;
    const bool gps_fresh =
        ras_elapsed(now, sys->perception.last_gps_ms) < RAS_NAV_GPS_TIMEOUT_MS;

    const bool healthy = health_run_cbit(&sys->health, &sys->imu,
                                         imu_fresh, gps_fresh, sys->battery_v);
    if (!healthy && sys->armed) {
        LOG_W("CBIT degraded: imu=%d bus=%d batt=%f",
              (int)sys->health.imu_ok, (int)sys->health.bus_ok,
              (double)sys->battery_v);
    }

    motor_watchdog(&sys->motor, now);
}

/* ------------------------------------------------------------------ */
/* Indicators                                                          */
/* ------------------------------------------------------------------ */

static void indicators_apply(ras_alert_t alert, ras_time_ms_t now)
{
    const uint32_t slow = (now / 500u) & 1u;    /* 1 Hz */
    const uint32_t fast = (now / 125u) & 1u;    /* 4 Hz */

    bool led_status = false, led_hazard = false, buzzer = false;
    switch (alert) {
    case RAS_ALERT_OFF:
        led_status = true;                       /* solid green heartbeat */
        break;
    case RAS_ALERT_INFO:
        led_hazard = (slow != 0u);
        break;
    case RAS_ALERT_WARN:
        led_hazard = (fast != 0u);
        buzzer     = (slow != 0u);
        break;
    case RAS_ALERT_CRITICAL:
        led_hazard = true;
        buzzer     = true;
        break;
    case RAS_ALERT_FAULT:
        led_status = (fast != 0u);
        led_hazard = (fast == 0u);
        buzzer     = (fast != 0u);
        break;
    default:
        break;
    }
    hal_gpio_write(HAL_GPIO_LED_STATUS, led_status);
    hal_gpio_write(HAL_GPIO_LED_HAZARD, led_hazard);
    hal_gpio_write(HAL_GPIO_BUZZER, buzzer);
}

/* ------------------------------------------------------------------ */
/* Bring-up                                                            */
/* ------------------------------------------------------------------ */

bool rider_system_init(rider_system_t *sys)
{
    hal_clock_init();
    hal_gpio_init();
    hal_adc_init();
    hal_i2c_init(400000u);
    hal_spi_init(1000000u);
    hal_uart_init(HAL_UART_GPS, 9600u);
    hal_uart_init(HAL_UART_TELEMETRY, 115200u);
    hal_uart_init(HAL_UART_VISION, 115200u);
    hal_pwm_init(RAS_PWM_HZ);

    log_init(telemetry_sink, LOG_LEVEL_INFO);
    log_set_time_source(now_ms_source);
    LOG_I("RAS boot: rider assistance firmware starting");

    perception_init(&sys->perception);
    hazard_fsm_init(&sys->fsm);
    health_init(&sys->health);
    event_log_init(&sys->events);
    motor_init(&sys->motor);
    gps_nmea_init(&sys->gps);
    ultrasonic_init(&sys->ultra, 20.0f);

    sys->last_logged_mode = RAS_MODE_INIT;
    sys->rider_throttle   = 0.0f;
    sys->loop_count       = 0u;

    /* IMU on the low I2C address; probe and configure. */
    const bool imu_ok = mpu6050_init(&sys->imu, MPU6050_ADDR_LOW);
    if (!imu_ok) {
        LOG_E("IMU not detected on I2C 0x%x", MPU6050_ADDR_LOW);
    }

    sys->battery_v = hal_adc_read_volts(HAL_ADC_BATTERY) * BATTERY_DIVIDER;
    const post_result_t post = health_run_post(&sys->health, &sys->imu, sys->battery_v);
    LOG_I("POST: %s (battery %f V)", health_post_name(post), (double)sys->battery_v);

    sys->armed = (post == POST_PASS);
    if (sys->armed) {
        attitude_kf_seed(&sys->perception.attitude, &sys->snap.imu);
    }

    hal_watchdog_init(RAS_WDT_TIMEOUT_MS);
    return sys->armed;
}

void rider_system_setup_tasks(rider_system_t *sys)
{
    scheduler_init(&sys->sched, now_us_source);
    const uint16_t imu_p   = (uint16_t)(RAS_TICK_HZ / RAS_TASK_IMU_HZ);
    const uint16_t ctrl_p  = (uint16_t)(RAS_TICK_HZ / RAS_TASK_CONTROL_HZ);
    const uint16_t range_p = (uint16_t)(RAS_TICK_HZ / RAS_TASK_RANGE_HZ);
    const uint16_t nav_p   = (uint16_t)(RAS_TICK_HZ / RAS_TASK_NAV_HZ);
    const uint16_t tele_p  = (uint16_t)(RAS_TICK_HZ / RAS_TASK_TELEMETRY_HZ);
    const uint16_t hlth_p  = (uint16_t)(RAS_TICK_HZ / RAS_TASK_HEALTH_HZ);

    scheduler_add(&sys->sched, "imu",     task_imu,       sys, imu_p,   600u);
    scheduler_add(&sys->sched, "control", task_control,   sys, ctrl_p,  900u);
    scheduler_add(&sys->sched, "range",   task_range,     sys, range_p, 400u);
    scheduler_add(&sys->sched, "nav",     task_nav,       sys, nav_p,   700u);
    scheduler_add(&sys->sched, "vision",  task_vision,    sys, range_p, 700u);
    scheduler_add(&sys->sched, "telem",   task_telemetry, sys, tele_p,  500u);
    scheduler_add(&sys->sched, "health",  task_health,    sys, hlth_p,  300u);
}

void rider_system_run(rider_system_t *sys)
{
    for (;;) {
        scheduler_run(&sys->sched);
        hal_watchdog_feed();
        /* Cooperative idle: nothing due, let the core nap until the next tick. */
    }
}
