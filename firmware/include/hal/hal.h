/**
 * @file    hal.h
 * @brief   Hardware abstraction layer facade for the TI MSP432P401R.
 *
 * Every peripheral the firmware touches is reached through one of these
 * narrow interfaces. Two back-ends implement them:
 *   - hal_msp432.c : register-level driver for the real MCU
 *   - hal_host.c   : deterministic simulation used by the unit tests and the
 *                    software-in-the-loop harness
 *
 * Keeping the logic behind this seam is what lets the entire perception ->
 * decision path be built and tested on a workstation with no hardware.
 */
#ifndef RAS_HAL_H
#define RAS_HAL_H

#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>

/* ---- Clock / time --------------------------------------------------- */
void          hal_clock_init(void);         /**< 48 MHz MCLK, SMCLK, etc. */
uint32_t      hal_millis(void);             /**< Monotonic ms since boot. */
uint32_t      hal_micros(void);             /**< Monotonic us since boot. */
void          hal_delay_ms(uint32_t ms);
void          hal_delay_us(uint32_t us);

/* ---- Interrupts ----------------------------------------------------- */
void          hal_irq_enable(void);
void          hal_irq_disable(void);
uint32_t      hal_irq_save(void);           /**< Disable + return PRIMASK. */
void          hal_irq_restore(uint32_t state);

/* ---- I2C (IMU) ------------------------------------------------------ */
typedef enum { HAL_I2C_OK = 0, HAL_I2C_NACK, HAL_I2C_TIMEOUT, HAL_I2C_BUSERR } hal_i2c_status_t;
void             hal_i2c_init(uint32_t bus_hz);
hal_i2c_status_t hal_i2c_write(uint8_t addr, const uint8_t *data, size_t len);
hal_i2c_status_t hal_i2c_read(uint8_t addr, uint8_t *data, size_t len);
hal_i2c_status_t hal_i2c_write_read(uint8_t addr, const uint8_t *w, size_t wlen,
                                    uint8_t *r, size_t rlen);

/* ---- SPI (optional secondary IMU / SD black box) -------------------- */
void          hal_spi_init(uint32_t bus_hz);
void          hal_spi_select(uint8_t cs, bool active);
uint8_t       hal_spi_transfer(uint8_t tx);
void          hal_spi_transfer_block(const uint8_t *tx, uint8_t *rx, size_t len);

/* ---- UART (GPS + telemetry) ----------------------------------------- */
typedef enum { HAL_UART_GPS = 0, HAL_UART_TELEMETRY, HAL_UART_VISION, HAL_UART_COUNT } hal_uart_id_t;
void          hal_uart_init(hal_uart_id_t id, uint32_t baud);
uint16_t      hal_uart_write(hal_uart_id_t id, const uint8_t *data, uint16_t len);
uint16_t      hal_uart_read(hal_uart_id_t id, uint8_t *data, uint16_t len);
uint16_t      hal_uart_available(hal_uart_id_t id);

/* ---- ADC (battery, analog IR range, throttle pot) ------------------- */
typedef enum {
    HAL_ADC_BATTERY = 0,
    HAL_ADC_IR_RANGE,
    HAL_ADC_THROTTLE,
    HAL_ADC_COUNT
} hal_adc_ch_t;
void          hal_adc_init(void);
uint16_t      hal_adc_read(hal_adc_ch_t ch);      /**< Raw 14-bit code. */
float         hal_adc_read_volts(hal_adc_ch_t ch);

/* ---- PWM (motor drive + brake actuator) ----------------------------- */
typedef enum { HAL_PWM_MOTOR = 0, HAL_PWM_BRAKE, HAL_PWM_COUNT } hal_pwm_ch_t;
void          hal_pwm_init(uint32_t freq_hz);
void          hal_pwm_set_duty(hal_pwm_ch_t ch, float duty);   /**< 0..1 */

/* ---- GPIO (motor enable, brake solenoid, indicators, buzzer) -------- */
typedef enum {
    HAL_GPIO_MOTOR_EN = 0,
    HAL_GPIO_MOTOR_DIR,
    HAL_GPIO_BRAKE_SOLENOID,
    HAL_GPIO_LED_STATUS,
    HAL_GPIO_LED_HAZARD,
    HAL_GPIO_BUZZER,
    HAL_GPIO_ULTRASONIC_TRIG,
    HAL_GPIO_COUNT
} hal_gpio_id_t;
void          hal_gpio_init(void);
void          hal_gpio_write(hal_gpio_id_t id, bool level);
bool          hal_gpio_read(hal_gpio_id_t id);

/* ---- Ultrasonic echo capture --------------------------------------- */
/** Fire a trigger pulse; the echo width is captured by a timer ISR.
 *  Returns the most recent measured round-trip time in microseconds, or 0 if
 *  no echo has been received since the last trigger. */
void          hal_ultrasonic_trigger(void);
uint32_t      hal_ultrasonic_echo_us(void);

/* ---- Watchdog ------------------------------------------------------- */
void          hal_watchdog_init(uint32_t timeout_ms);
void          hal_watchdog_feed(void);

/* ---- System --------------------------------------------------------- */
void          hal_system_reset(void);
float         hal_cpu_temp_c(void);
uint32_t      hal_reset_cause(void);

#endif /* RAS_HAL_H */
