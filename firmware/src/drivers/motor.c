#include "drivers/motor.h"
#include "hal/hal.h"
#include "ras_config.h"
#include "util/mathutil.h"

/* If no fresh command arrives within this window the output stage assumes the
 * control loop has died and fails to the braked state. */
#define MOTOR_COMMAND_TIMEOUT_MS 150u

void motor_init(motor_t *m)
{
    m->applied_throttle  = 0.0f;
    m->applied_brake     = 0.0f;
    m->drive_enabled     = false;
    m->emergency_latched = false;
    m->last_command_ms   = 0u;
    m->estop_events      = 0u;

    hal_pwm_set_duty(HAL_PWM_MOTOR, 0.0f);
    hal_pwm_set_duty(HAL_PWM_BRAKE, 0.0f);
    hal_gpio_write(HAL_GPIO_MOTOR_EN, false);
    hal_gpio_write(HAL_GPIO_BRAKE_SOLENOID, false);
}

void motor_emergency_stop(motor_t *m)
{
    if (!m->emergency_latched) {
        m->estop_events++;
    }
    m->emergency_latched = true;
    m->drive_enabled     = false;
    m->applied_throttle  = 0.0f;
    m->applied_brake     = RAS_BRAKE_EMERGENCY_DUTY;

    /* Hardware interlocks, applied directly and in a safe order: kill drive
     * first, then command maximum braking. */
    hal_gpio_write(HAL_GPIO_MOTOR_EN, false);
    hal_pwm_set_duty(HAL_PWM_MOTOR, 0.0f);
    hal_pwm_set_duty(HAL_PWM_BRAKE, RAS_BRAKE_EMERGENCY_DUTY);
    hal_gpio_write(HAL_GPIO_BRAKE_SOLENOID, true);
}

void motor_apply(motor_t *m, float rider_throttle,
                 const ras_action_t *act, ras_time_ms_t now_ms)
{
    m->last_command_ms = now_ms;

    if (act->emergency_brake) {
        motor_emergency_stop(m);
        return;
    }

    /* Leaving an emergency only happens through an explicitly non-E-brake
     * command, so a transient cannot silently re-enable drive. */
    m->emergency_latched = false;

    const float throttle = ras_clampf(rider_throttle, 0.0f, 1.0f) *
                           ras_clampf(act->throttle_limit, 0.0f, 1.0f);

    if (act->cut_drive || throttle <= 0.0f) {
        m->drive_enabled    = false;
        m->applied_throttle = 0.0f;
        hal_gpio_write(HAL_GPIO_MOTOR_EN, false);
        hal_pwm_set_duty(HAL_PWM_MOTOR, 0.0f);
    } else {
        m->drive_enabled    = true;
        m->applied_throttle = throttle;
        hal_gpio_write(HAL_GPIO_MOTOR_EN, true);
        hal_gpio_write(HAL_GPIO_MOTOR_DIR, true);       /* forward */
        hal_pwm_set_duty(HAL_PWM_MOTOR, throttle);
    }

    m->applied_brake = ras_clampf(act->brake_demand, 0.0f, 1.0f);
    hal_pwm_set_duty(HAL_PWM_BRAKE, m->applied_brake);
    hal_gpio_write(HAL_GPIO_BRAKE_SOLENOID, m->applied_brake > 0.5f);
}

void motor_watchdog(motor_t *m, ras_time_ms_t now_ms)
{
    if (ras_elapsed(now_ms, m->last_command_ms) > MOTOR_COMMAND_TIMEOUT_MS) {
        motor_emergency_stop(m);            /* controller silent: fail braked */
    }
}
