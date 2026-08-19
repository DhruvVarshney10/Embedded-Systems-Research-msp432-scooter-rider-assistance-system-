/**
 * @file    motor.h
 * @brief   Drive-motor and brake-actuator output stage.
 *
 * Translates the arbitrated action vector into PWM duty cycles and GPIO
 * states, and enforces the hardware-side safety interlocks that must hold
 * regardless of what the decision layer asks for:
 *   - drive PWM is forced to zero whenever drive is cut or E-brake is active;
 *   - the brake solenoid engages on E-brake even if PWM were to fail;
 *   - a command watchdog latches the brake on if the control loop goes quiet.
 */
#ifndef RAS_MOTOR_H
#define RAS_MOTOR_H

#include "ras_types.h"

#include <stdbool.h>

typedef struct {
    float         applied_throttle;   /**< Last duty sent to the motor. */
    float         applied_brake;      /**< Last duty sent to the brake. */
    bool          drive_enabled;
    bool          emergency_latched;
    ras_time_ms_t last_command_ms;
    uint32_t      estop_events;
} motor_t;

void motor_init(motor_t *m);

/**
 * @brief Apply one action vector.
 * @param rider_throttle  raw rider demand, 0..1, before the FSM ceiling
 * @param act             arbitrated action from the hazard FSM
 * @param now_ms          current time (for the command watchdog)
 */
void motor_apply(motor_t *m, float rider_throttle,
                 const ras_action_t *act, ras_time_ms_t now_ms);

/** Force the safe state: drive off, brake on. Idempotent. */
void motor_emergency_stop(motor_t *m);

/** Call periodically; latches the brake if commands stop arriving. */
void motor_watchdog(motor_t *m, ras_time_ms_t now_ms);

#endif /* RAS_MOTOR_H */
