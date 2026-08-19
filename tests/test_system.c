/* End-to-end test: run the assembled firmware against the IMU model + HAL sim
 * and confirm POST arms the system and an obstacle triggers emergency braking
 * through the real driver + fusion + FSM + actuation path. */
#if defined(RAS_HOST)
#include "app/rider_system.h"
#include "hal/hal.h"
#include "hal/hal_sim.h"
#include "sim/imu_model.h"
#include "test_framework.h"

#include <string.h>

TF_INIT();

static imu_model_t g_model;
static hal_i2c_status_t hook(uint8_t a, const uint8_t *w, size_t wl,
                             uint8_t *r, size_t rl)
{
    return imu_model_i2c(&g_model, a, w, wl, r, rl);
}

static void pump(rider_system_t *sys, uint32_t ms)
{
    for (uint32_t i = 0; i < ms; i++) {
        scheduler_tick(&sys->sched);
        scheduler_run(&sys->sched);
        hal_sim_advance_ms(1u);
    }
}

static void test_post_arms_system(void)
{
    imu_model_init(&g_model);
    hal_sim_set_i2c_hook(hook);
    hal_sim_set_adc(HAL_ADC_BATTERY, 4.0f);
    hal_sim_set_adc(HAL_ADC_THROTTLE, 1.0f);
    imu_model_set_motion(&g_model, 0, 0, 0, 0, 0, 0);

    static rider_system_t sys;
    const bool armed = rider_system_init(&sys);
    rider_system_setup_tasks(&sys);
    CHECK(armed);
    CHECK(sys.health.post == POST_PASS);
}

static void test_obstacle_triggers_estop(void)
{
    imu_model_init(&g_model);
    hal_sim_set_i2c_hook(hook);
    hal_sim_set_adc(HAL_ADC_BATTERY, 4.0f);
    hal_sim_set_adc(HAL_ADC_THROTTLE, 1.0f);
    imu_model_set_motion(&g_model, 0, 0, 0, 0, 0, 0);

    static rider_system_t sys;
    rider_system_init(&sys);
    rider_system_setup_tasks(&sys);

    /* Put a wall 0.3 m ahead: echo time = 2*d/c. */
    const float c = 331.3f + 0.606f * 20.0f;
    hal_sim_set_echo_us((uint32_t)(0.3f / c * 2.0f * 1e6f));

    pump(&sys, 500);
    CHECK(sys.fsm.det[RAS_HZ_OBSTACLE].active);
    CHECK(sys.fsm.mode == RAS_MODE_EMERGENCY);
    CHECK(hal_sim_get_pwm(HAL_PWM_MOTOR) < 0.01f);     /* drive killed */
    CHECK(hal_sim_get_pwm(HAL_PWM_BRAKE) > 0.5f);      /* brake applied */
    CHECK(hal_sim_get_gpio(HAL_GPIO_BRAKE_SOLENOID));  /* solenoid engaged */
}

int main(void)
{
    printf("test_system (SIL):\n");
    RUN_TEST(test_post_arms_system);
    RUN_TEST(test_obstacle_triggers_estop);
    TF_SUMMARY();
}
#else
int main(void) { return 0; }
#endif
