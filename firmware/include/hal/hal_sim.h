/**
 * @file    hal_sim.h
 * @brief   Injection hooks exposed by the host HAL back-end for the SIL
 *          harness and unit tests. Present only when RAS_HOST is defined.
 */
#ifndef RAS_HAL_SIM_H
#define RAS_HAL_SIM_H

#include "hal/hal.h"

#include <stddef.h>

void     hal_sim_advance_us(uint32_t us);
void     hal_sim_advance_ms(uint32_t ms);
void     hal_sim_set_i2c_hook(hal_i2c_status_t (*fn)(uint8_t, const uint8_t *,
                                                     size_t, uint8_t *, size_t));
void     hal_sim_uart_inject(hal_uart_id_t id, const char *s);
void     hal_sim_uart_inject_n(hal_uart_id_t id, const uint8_t *data, uint16_t len);
uint16_t hal_sim_uart_drain_tx(hal_uart_id_t id, uint8_t *out, uint16_t max);
void     hal_sim_set_adc(hal_adc_ch_t ch, float volts);
float    hal_sim_get_pwm(hal_pwm_ch_t ch);
bool     hal_sim_get_gpio(hal_gpio_id_t id);
void     hal_sim_set_echo_us(uint32_t us);

#endif /* RAS_HAL_SIM_H */
