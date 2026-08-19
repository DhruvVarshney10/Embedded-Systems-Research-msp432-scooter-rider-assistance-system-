/**
 * @file    hal_host.c
 * @brief   Host / simulation back-end for the HAL.
 *
 * Provides a deterministic, hardware-free implementation of every hal_*
 * entry point so the full firmware can be built and exercised on a
 * workstation. Time is a plain counter advanced by hal_sim_advance_ms(); the
 * sensor inputs are driven by the SIL harness through the injection hooks at
 * the bottom of this file.
 *
 * This file is compiled only for the `host` and `test` targets (RAS_HOST).
 */
#if defined(RAS_HOST)

#include "hal/hal.h"
#include "hal/hal_sim.h"

#include <stdio.h>
#include <string.h>

/* ---- Simulated time ------------------------------------------------- */
static uint64_t s_micros;

void     hal_clock_init(void)      { s_micros = 0u; }
uint32_t hal_millis(void)          { return (uint32_t)(s_micros / 1000u); }
uint32_t hal_micros(void)          { return (uint32_t)s_micros; }
void     hal_delay_ms(uint32_t ms) { s_micros += (uint64_t)ms * 1000u; }
void     hal_delay_us(uint32_t us) { s_micros += us; }

void hal_sim_advance_us(uint32_t us) { s_micros += us; }
void hal_sim_advance_ms(uint32_t ms) { s_micros += (uint64_t)ms * 1000u; }

/* ---- Interrupts (no-ops on host) ------------------------------------ */
void     hal_irq_enable(void)  {}
void     hal_irq_disable(void) {}
uint32_t hal_irq_save(void)    { return 0u; }
void     hal_irq_restore(uint32_t s) { (void)s; }

/* ---- I2C: backed by a register-file model of the IMU ---------------- */
static hal_i2c_status_t (*s_i2c_hook)(uint8_t, const uint8_t *, size_t,
                                      uint8_t *, size_t);

void hal_i2c_init(uint32_t bus_hz) { (void)bus_hz; }

hal_i2c_status_t hal_i2c_write(uint8_t addr, const uint8_t *data, size_t len)
{
    if (s_i2c_hook != NULL) {
        return s_i2c_hook(addr, data, len, NULL, 0u);
    }
    return HAL_I2C_OK;
}

hal_i2c_status_t hal_i2c_read(uint8_t addr, uint8_t *data, size_t len)
{
    if (s_i2c_hook != NULL) {
        return s_i2c_hook(addr, NULL, 0u, data, len);
    }
    memset(data, 0, len);
    return HAL_I2C_OK;
}

hal_i2c_status_t hal_i2c_write_read(uint8_t addr, const uint8_t *w, size_t wlen,
                                    uint8_t *r, size_t rlen)
{
    if (s_i2c_hook != NULL) {
        return s_i2c_hook(addr, w, wlen, r, rlen);
    }
    if (r != NULL) {
        memset(r, 0, rlen);
    }
    return HAL_I2C_OK;
}

void hal_sim_set_i2c_hook(hal_i2c_status_t (*fn)(uint8_t, const uint8_t *,
                                                 size_t, uint8_t *, size_t))
{
    s_i2c_hook = fn;
}

/* ---- SPI ------------------------------------------------------------ */
void    hal_spi_init(uint32_t hz) { (void)hz; }
void    hal_spi_select(uint8_t cs, bool a) { (void)cs; (void)a; }
uint8_t hal_spi_transfer(uint8_t tx) { return tx; }
void    hal_spi_transfer_block(const uint8_t *tx, uint8_t *rx, size_t len)
{
    if (rx != NULL && tx != NULL) {
        memcpy(rx, tx, len);
    }
}

/* ---- UART: string queues -------------------------------------------- */
#define SIM_UART_CAP 512u
typedef struct {
    uint8_t  buf[SIM_UART_CAP];
    uint16_t head, tail;
} sim_uart_t;
static sim_uart_t s_rx[HAL_UART_COUNT];
static sim_uart_t s_tx[HAL_UART_COUNT];

static void su_put(sim_uart_t *u, uint8_t b)
{
    uint16_t n = (uint16_t)((u->head + 1u) % SIM_UART_CAP);
    if (n != u->tail) {
        u->buf[u->head] = b;
        u->head = n;
    }
}
static bool su_get(sim_uart_t *u, uint8_t *b)
{
    if (u->head == u->tail) {
        return false;
    }
    *b = u->buf[u->tail];
    u->tail = (uint16_t)((u->tail + 1u) % SIM_UART_CAP);
    return true;
}

void hal_uart_init(hal_uart_id_t id, uint32_t baud)
{
    (void)baud;
    memset(&s_rx[id], 0, sizeof(s_rx[id]));
    memset(&s_tx[id], 0, sizeof(s_tx[id]));
}

uint16_t hal_uart_write(hal_uart_id_t id, const uint8_t *data, uint16_t len)
{
    for (uint16_t i = 0u; i < len; i++) {
        su_put(&s_tx[id], data[i]);
    }
    return len;
}

uint16_t hal_uart_read(hal_uart_id_t id, uint8_t *data, uint16_t len)
{
    uint16_t n = 0u;
    while (n < len && su_get(&s_rx[id], &data[n])) {
        n++;
    }
    return n;
}

uint16_t hal_uart_available(hal_uart_id_t id)
{
    return (uint16_t)((s_rx[id].head - s_rx[id].tail + SIM_UART_CAP) % SIM_UART_CAP);
}

void hal_sim_uart_inject(hal_uart_id_t id, const char *s)
{
    for (const char *p = s; *p != '\0'; p++) {
        su_put(&s_rx[id], (uint8_t)*p);
    }
}

void hal_sim_uart_inject_n(hal_uart_id_t id, const uint8_t *data, uint16_t len)
{
    for (uint16_t i = 0u; i < len; i++) {
        su_put(&s_rx[id], data[i]);   /* binary-safe: embedded 0x00 preserved */
    }
}

uint16_t hal_sim_uart_drain_tx(hal_uart_id_t id, uint8_t *out, uint16_t max)
{
    uint16_t n = 0u;
    while (n < max && su_get(&s_tx[id], &out[n])) {
        n++;
    }
    return n;
}

/* ---- ADC ------------------------------------------------------------ */
static float s_adc_v[HAL_ADC_COUNT] = { 4.0f, 1.65f, 0.0f };  /* batt via /3 */

void     hal_adc_init(void) {}
uint16_t hal_adc_read(hal_adc_ch_t ch) { return (uint16_t)(s_adc_v[ch] / 3.3f * 16383.0f); }
float    hal_adc_read_volts(hal_adc_ch_t ch) { return s_adc_v[ch]; }
void     hal_sim_set_adc(hal_adc_ch_t ch, float volts) { s_adc_v[ch] = volts; }

/* ---- PWM / GPIO ----------------------------------------------------- */
static float s_pwm[HAL_PWM_COUNT];
static bool  s_gpio[HAL_GPIO_COUNT];

void  hal_pwm_init(uint32_t hz) { (void)hz; }
void  hal_pwm_set_duty(hal_pwm_ch_t ch, float d) { s_pwm[ch] = d; }
float hal_sim_get_pwm(hal_pwm_ch_t ch) { return s_pwm[ch]; }

void hal_gpio_init(void) { memset(s_gpio, 0, sizeof(s_gpio)); }
void hal_gpio_write(hal_gpio_id_t id, bool level) { s_gpio[id] = level; }
bool hal_gpio_read(hal_gpio_id_t id) { return s_gpio[id]; }
bool hal_sim_get_gpio(hal_gpio_id_t id) { return s_gpio[id]; }

/* ---- Ultrasonic ----------------------------------------------------- */
static uint32_t s_echo_us;
void     hal_ultrasonic_trigger(void) {}
uint32_t hal_ultrasonic_echo_us(void) { return s_echo_us; }
void     hal_sim_set_echo_us(uint32_t us) { s_echo_us = us; }

/* ---- Watchdog / system ---------------------------------------------- */
void     hal_watchdog_init(uint32_t ms) { (void)ms; }
void     hal_watchdog_feed(void) {}
void     hal_system_reset(void) {}
float    hal_cpu_temp_c(void) { return 25.0f; }
uint32_t hal_reset_cause(void) { return 0u; }

#endif /* RAS_HOST */
