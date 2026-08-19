/**
 * @file    rider_system.h
 * @brief   Top-level application object: owns every subsystem and wires the
 *          rate-group tasks that make up the perception -> decision ->
 *          actuation loop.
 *
 * This header is deliberately usable from a host harness: rider_system_init()
 * and the individual task entry points take no globals, so the whole
 * application can be single-stepped in software-in-the-loop tests.
 */
#ifndef RAS_RIDER_SYSTEM_H
#define RAS_RIDER_SYSTEM_H

#include "app/hazard_fsm.h"
#include "app/health.h"
#include "app/perception.h"
#include "app/scheduler.h"
#include "app/telemetry.h"
#include "drivers/gps_nmea.h"
#include "drivers/motor.h"
#include "drivers/mpu6050.h"
#include "drivers/ultrasonic.h"

typedef struct {
    scheduler_t       sched;
    perception_t      perception;
    hazard_fsm_t      fsm;
    health_t          health;
    event_log_t       events;

    mpu6050_t         imu;
    gps_nmea_t        gps;
    ultrasonic_t      ultra;
    motor_t           motor;

    ras_perception_t  snap;          /**< Latest fused snapshot. */
    ras_action_t      action;        /**< Latest arbitrated action. */
    ras_mode_t        last_logged_mode;

    float             rider_throttle; /**< Sampled rider demand, 0..1. */
    float             battery_v;
    bool              armed;          /**< POST passed, loop live. */
    uint32_t          loop_count;
} rider_system_t;

/** Bring up clocks, peripherals, drivers, and run POST. Returns armed state. */
bool rider_system_init(rider_system_t *sys);

/** Register the rate-group tasks with the scheduler. */
void rider_system_setup_tasks(rider_system_t *sys);

/** Never-returning main loop; feeds the watchdog and runs due tasks. */
void rider_system_run(rider_system_t *sys);

/* Task entry points (exposed for the SIL harness and unit tests). */
void task_imu(void *ctx);
void task_range(void *ctx);
void task_nav(void *ctx);
void task_vision(void *ctx);
void task_control(void *ctx);
void task_telemetry(void *ctx);
void task_health(void *ctx);

#endif /* RAS_RIDER_SYSTEM_H */
