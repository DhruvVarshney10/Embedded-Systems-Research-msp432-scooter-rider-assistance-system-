/**
 * @file    hal_msp432.c
 * @brief   Bare-metal HAL back-end for the TI MSP432P401R (Cortex-M4F @ 48 MHz).
 *
 * Register-level bring-up of SysTick, DIO, eUSCI_B0 (I2C), eUSCI_A2 (GPS UART),
 * eUSCI_A0 (telemetry UART), Timer_A0 (motor/brake PWM), Timer_A2 (ultrasonic
 * echo capture), ADC14 and WDT_A. UART receive is interrupt-driven into per-
 * port ring buffers; the ultrasonic echo width is captured in a Timer_A ISR.
 *
 * Compiled only for the on-target build (RAS_TARGET). It is intentionally
 * DriverLib-free so the exact device interaction is visible in one file; on a
 * production build you may prefer TI DriverLib, in which case swap this file.
 */
#if defined(RAS_TARGET)

#include "hal/hal.h"
#include "board/msp432p401r.h"
#include "ras_config.h"
#include "util/ring_buffer.h"

#include <stddef.h>

/* ------------------------------------------------------------------ */
/* Time base                                                           */
/* ------------------------------------------------------------------ */
static volatile uint32_t s_millis;
static volatile uint32_t s_micros_hi;   /* SysTick wraps every 1 ms */

void SysTick_Handler(void)
{
    s_millis++;
}

void hal_clock_init(void)
{
    /* Unlock CS, select DCO = 48 MHz for MCLK, /4 = 12 MHz for SMCLK.
     * (On silicon this also requires the correct core voltage + flash wait
     * states via PCM/FLCTL; those are elided here for brevity and set by the
     * startup file's SystemInit().) */
    CS->KEY  = CS_KEY_VAL;
    CS->CTL0 = (5u << 16);              /* DCORSEL = 48 MHz range */
    CS->CTL1 = (3u << 0) | (2u << 4) | (2u << 8); /* MCLK=DCO, SMCLK=/4 */
    CS->KEY  = 0u;

    /* 1 kHz SysTick from the 48 MHz core clock. */
    SysTick->LOAD = (CPU_CLOCK_HZ / RAS_TICK_HZ) - 1u;
    SysTick->VAL  = 0u;
    SysTick->CTRL = SysTick_CTRL_ENABLE | SysTick_CTRL_TICKINT |
                    SysTick_CTRL_CLKSOURCE;
    s_millis    = 0u;
    s_micros_hi = 0u;
}

uint32_t hal_millis(void)
{
    return s_millis;
}

uint32_t hal_micros(void)
{
    /* Compose ms with the down-counting SysTick fraction for ~us resolution. */
    uint32_t ms, frac;
    do {
        ms   = s_millis;
        frac = SysTick->VAL;
    } while (ms != s_millis);          /* retry across a tick edge */
    const uint32_t reload = (CPU_CLOCK_HZ / RAS_TICK_HZ);
    const uint32_t elapsed_ticks = reload - frac;
    return ms * 1000u + (elapsed_ticks / (CPU_CLOCK_HZ / 1000000u));
}

void hal_delay_ms(uint32_t ms)
{
    const uint32_t start = s_millis;
    while ((s_millis - start) < ms) {
        __asm volatile ("wfi");
    }
}

void hal_delay_us(uint32_t us)
{
    const uint32_t start = hal_micros();
    while ((hal_micros() - start) < us) {
        /* busy-wait */
    }
}

/* ------------------------------------------------------------------ */
/* Interrupt primitives                                                */
/* ------------------------------------------------------------------ */
void hal_irq_enable(void)  { __asm volatile ("cpsie i"); }
void hal_irq_disable(void) { __asm volatile ("cpsid i"); }

uint32_t hal_irq_save(void)
{
    uint32_t primask;
    __asm volatile ("mrs %0, primask" : "=r"(primask));
    __asm volatile ("cpsid i");
    return primask;
}

void hal_irq_restore(uint32_t state)
{
    if ((state & 1u) == 0u) {
        __asm volatile ("cpsie i");
    }
}

/* ------------------------------------------------------------------ */
/* I2C on eUSCI_B0 (P1.6 SDA, P1.7 SCL)                                */
/* ------------------------------------------------------------------ */
#define I2C_TIMEOUT_LOOPS 100000u

void hal_i2c_init(uint32_t bus_hz)
{
    EUSCI_B0->CTLW0 = UCSWRST;                       /* hold in reset */
    EUSCI_B0->CTLW0 |= UCMODE_3 | UCMST | UCSSEL_2 | UCSYNC;
    EUSCI_B0->BRW    = (uint16_t)(SMCLK_HZ / bus_hz);
    P1->SEL0 |= (1u << 6) | (1u << 7);               /* primary module fn */
    P1->SEL1 &= (uint16_t)~((1u << 6) | (1u << 7));
    EUSCI_B0->CTLW0 &= (uint16_t)~UCSWRST;           /* release */
}

static hal_i2c_status_t i2c_wait(uint16_t flag)
{
    uint32_t guard = I2C_TIMEOUT_LOOPS;
    while ((EUSCI_B0->IFG & flag) == 0u) {
        if (EUSCI_B0->IFG & UCNACKIFG) {
            return HAL_I2C_NACK;
        }
        if (--guard == 0u) {
            return HAL_I2C_TIMEOUT;
        }
    }
    return HAL_I2C_OK;
}

hal_i2c_status_t hal_i2c_write(uint8_t addr, const uint8_t *data, size_t len)
{
    EUSCI_B0->I2CSA = addr;
    EUSCI_B0->CTLW0 |= UCTR | UCTXSTT;               /* transmit + start */

    for (size_t i = 0u; i < len; i++) {
        const hal_i2c_status_t st = i2c_wait(UCTXIFG0);
        if (st != HAL_I2C_OK) {
            EUSCI_B0->CTLW0 |= UCTXSTP;
            return st;
        }
        EUSCI_B0->TXBUF = data[i];
    }
    (void)i2c_wait(UCTXIFG0);
    EUSCI_B0->CTLW0 |= UCTXSTP;                       /* stop */
    while (EUSCI_B0->CTLW0 & UCTXSTP) { }
    return HAL_I2C_OK;
}

hal_i2c_status_t hal_i2c_read(uint8_t addr, uint8_t *data, size_t len)
{
    EUSCI_B0->I2CSA = addr;
    EUSCI_B0->CTLW0 &= (uint16_t)~UCTR;              /* receive */
    EUSCI_B0->CTLW0 |= UCTXSTT;

    for (size_t i = 0u; i < len; i++) {
        if (i == (len - 1u)) {
            /* Set stop before the last byte so a NACK closes the transfer. */
            while (EUSCI_B0->CTLW0 & UCTXSTT) { }
            EUSCI_B0->CTLW0 |= UCTXSTP;
        }
        const hal_i2c_status_t st = i2c_wait(UCRXIFG0);
        if (st != HAL_I2C_OK) {
            return st;
        }
        data[i] = (uint8_t)EUSCI_B0->RXBUF;
    }
    while (EUSCI_B0->CTLW0 & UCTXSTP) { }
    return HAL_I2C_OK;
}

hal_i2c_status_t hal_i2c_write_read(uint8_t addr, const uint8_t *w, size_t wlen,
                                    uint8_t *r, size_t rlen)
{
    const hal_i2c_status_t st = hal_i2c_write(addr, w, wlen);
    if (st != HAL_I2C_OK) {
        return st;
    }
    return hal_i2c_read(addr, r, rlen);
}

/* ------------------------------------------------------------------ */
/* SPI on eUSCI_B1 (secondary sensors / SD)                            */
/* ------------------------------------------------------------------ */
void hal_spi_init(uint32_t bus_hz)
{
    EUSCI_B1->CTLW0  = UCSWRST;
    EUSCI_B1->CTLW0 |= UCMST | UCSYNC | UCSSEL_2 | (1u << 15) | (1u << 14);
    EUSCI_B1->BRW    = (uint16_t)(SMCLK_HZ / bus_hz);
    EUSCI_B1->CTLW0 &= (uint16_t)~UCSWRST;
}

void hal_spi_select(uint8_t cs, bool active)
{
    /* Chip selects on P5.0 / P5.1, active low. */
    if (active) {
        P5->OUT &= (uint16_t)~(1u << cs);
    } else {
        P5->OUT |= (uint16_t)(1u << cs);
    }
}

uint8_t hal_spi_transfer(uint8_t tx)
{
    while ((EUSCI_B1->IFG & UCTXIFG0) == 0u) { }
    EUSCI_B1->TXBUF = tx;
    while ((EUSCI_B1->IFG & UCRXIFG0) == 0u) { }
    return (uint8_t)EUSCI_B1->RXBUF;
}

void hal_spi_transfer_block(const uint8_t *tx, uint8_t *rx, size_t len)
{
    for (size_t i = 0u; i < len; i++) {
        const uint8_t out = (tx != NULL) ? tx[i] : 0xFFu;
        const uint8_t in  = hal_spi_transfer(out);
        if (rx != NULL) {
            rx[i] = in;
        }
    }
}

/* ------------------------------------------------------------------ */
/* UART: eUSCI_A2 = GPS (9600), eUSCI_A0 = telemetry (115200)          */
/* ------------------------------------------------------------------ */
static uint8_t s_gps_rx_storage[256];
static uint8_t s_tlm_rx_storage[128];
static uint8_t s_vis_rx_storage[256];
static ring_buffer_t s_uart_rx[HAL_UART_COUNT];

static EUSCI_A_Type *const k_uart[HAL_UART_COUNT] = { EUSCI_A2, EUSCI_A0, EUSCI_A1 };

static void uart_configure(EUSCI_A_Type *u, uint32_t baud)
{
    /* Oversampling baud generator from 12 MHz SMCLK. */
    const uint32_t n = SMCLK_HZ / baud;
    u->CTLW0  = UCSWRST;
    u->CTLW0 |= UCSSEL_2;
    u->BRW    = (uint16_t)(n / 16u);
    u->MCTLW  = (uint16_t)(((n % 16u) << 4) | (1u << 0));   /* UCOS16 */
    u->CTLW0 &= (uint16_t)~UCSWRST;
    u->IE    |= UCRXIFG0;                                    /* RX interrupt */
}

void hal_uart_init(hal_uart_id_t id, uint32_t baud)
{
    switch (id) {
    case HAL_UART_GPS:
        rb_init(&s_uart_rx[id], s_gps_rx_storage, sizeof(s_gps_rx_storage));
        P3->SEL0 |= (1u << 2) | (1u << 3);      /* P3.2/3.3 = UCA2 RXD/TXD */
        nvic_enable_irq(INT_EUSCIA2);
        break;
    case HAL_UART_VISION:
        rb_init(&s_uart_rx[id], s_vis_rx_storage, sizeof(s_vis_rx_storage));
        P2->SEL0 |= (1u << 2) | (1u << 3);      /* P2.2/2.3 = UCA1 RXD/TXD */
        nvic_enable_irq(INT_EUSCIA1);
        break;
    case HAL_UART_TELEMETRY:
    default:
        rb_init(&s_uart_rx[id], s_tlm_rx_storage, sizeof(s_tlm_rx_storage));
        P1->SEL0 |= (1u << 2) | (1u << 3);      /* P1.2/1.3 = UCA0 RXD/TXD */
        break;
    }
    uart_configure(k_uart[id], baud);
}

void EUSCIA2_IRQHandler(void)
{
    if (EUSCI_A2->IFG & UCRXIFG0) {
        (void)rb_put(&s_uart_rx[HAL_UART_GPS], (uint8_t)EUSCI_A2->RXBUF);
    }
}

void EUSCIA1_IRQHandler(void)
{
    if (EUSCI_A1->IFG & UCRXIFG0) {
        (void)rb_put(&s_uart_rx[HAL_UART_VISION], (uint8_t)EUSCI_A1->RXBUF);
    }
}

uint16_t hal_uart_write(hal_uart_id_t id, const uint8_t *data, uint16_t len)
{
    EUSCI_A_Type *u = k_uart[id];
    for (uint16_t i = 0u; i < len; i++) {
        while ((u->IFG & UCTXIFG0) == 0u) { }
        u->TXBUF = data[i];
    }
    return len;
}

uint16_t hal_uart_read(hal_uart_id_t id, uint8_t *data, uint16_t len)
{
    return rb_read(&s_uart_rx[id], data, len);
}

uint16_t hal_uart_available(hal_uart_id_t id)
{
    return rb_count(&s_uart_rx[id]);
}

/* ------------------------------------------------------------------ */
/* ADC14: battery (A0), IR range (A1), throttle (A2)                   */
/* ------------------------------------------------------------------ */
static const uint8_t k_adc_input[HAL_ADC_COUNT] = { 0u, 1u, 2u };

void hal_adc_init(void)
{
    ADC14->CTL0 = ADC14_CTL0_ON | ADC14_CTL0_SHP | ADC14_CTL0_SSEL_4 |
                  (0x1Fu << 8) /* sample time */;
    ADC14->CTL1 = ADC14_CTL1_RES_14;
    P5->SEL0 |= (1u << 5) | (1u << 4);       /* A0/A1 on P5.5/P5.4 */
    P5->SEL1 |= (1u << 5) | (1u << 4);
    P4->SEL0 |= (1u << 7);                    /* A6/throttle example */
    P4->SEL1 |= (1u << 7);
}

uint16_t hal_adc_read(hal_adc_ch_t ch)
{
    ADC14->MCTL[0] = k_adc_input[ch];
    ADC14->CTL0 |= ADC14_CTL0_ENC | ADC14_CTL0_SC;
    while ((ADC14->CTL0 & ADC14_CTL0_SC) != 0u) { }
    return (uint16_t)(ADC14->MEM[0] & 0x3FFFu);
}

float hal_adc_read_volts(hal_adc_ch_t ch)
{
    return (float)hal_adc_read(ch) / 16383.0f * 3.3f;
}

/* ------------------------------------------------------------------ */
/* PWM on Timer_A0: motor = CCR1 (P2.4), brake = CCR2 (P2.5)           */
/* ------------------------------------------------------------------ */
static uint16_t s_pwm_period;

void hal_pwm_init(uint32_t freq_hz)
{
    s_pwm_period = (uint16_t)(SMCLK_HZ / freq_hz);
    TIMER_A0->CTL   = TASSEL_2 | MC_1;               /* SMCLK, up mode */
    TIMER_A0->CCR[0] = s_pwm_period - 1u;
    TIMER_A0->CCTL[1] = OUTMOD_7;
    TIMER_A0->CCTL[2] = OUTMOD_7;
    TIMER_A0->CCR[1] = 0u;
    TIMER_A0->CCR[2] = 0u;
    P2->SEL0 |= (1u << 4) | (1u << 5);
    P2->DIR  |= (1u << 4) | (1u << 5);
}

void hal_pwm_set_duty(hal_pwm_ch_t ch, float duty)
{
    if (duty < 0.0f) { duty = 0.0f; }
    if (duty > 1.0f) { duty = 1.0f; }
    const uint16_t cmp = (uint16_t)(duty * (float)s_pwm_period);
    TIMER_A0->CCR[(ch == HAL_PWM_MOTOR) ? 1u : 2u] = cmp;
}

/* ------------------------------------------------------------------ */
/* GPIO map                                                            */
/* ------------------------------------------------------------------ */
typedef struct { DIO_PORT_Type *port; uint16_t pin; bool input; } gpio_map_t;
static const gpio_map_t k_gpio[HAL_GPIO_COUNT] = {
    [HAL_GPIO_MOTOR_EN]        = { P2, (1u << 6), false },
    [HAL_GPIO_MOTOR_DIR]       = { P2, (1u << 7), false },
    [HAL_GPIO_BRAKE_SOLENOID]  = { P3, (1u << 0), false },
    [HAL_GPIO_LED_STATUS]      = { P1, (1u << 0), false },
    [HAL_GPIO_LED_HAZARD]      = { P2, (1u << 0), false },
    [HAL_GPIO_BUZZER]          = { P3, (1u << 5), false },
    [HAL_GPIO_ULTRASONIC_TRIG] = { P6, (1u << 6), false },
};

void hal_gpio_init(void)
{
    for (uint8_t i = 0u; i < HAL_GPIO_COUNT; i++) {
        const gpio_map_t *g = &k_gpio[i];
        g->port->SEL0 &= (uint16_t)~g->pin;
        g->port->SEL1 &= (uint16_t)~g->pin;
        if (g->input) {
            g->port->DIR &= (uint16_t)~g->pin;
        } else {
            g->port->DIR |= g->pin;
            g->port->OUT &= (uint16_t)~g->pin;
        }
    }
}

void hal_gpio_write(hal_gpio_id_t id, bool level)
{
    const gpio_map_t *g = &k_gpio[id];
    if (level) {
        g->port->OUT |= g->pin;
    } else {
        g->port->OUT &= (uint16_t)~g->pin;
    }
}

bool hal_gpio_read(hal_gpio_id_t id)
{
    const gpio_map_t *g = &k_gpio[id];
    return (g->port->IN & g->pin) != 0u;
}

/* ------------------------------------------------------------------ */
/* Ultrasonic echo capture on Timer_A2 CCR1 (P5.6)                     */
/* ------------------------------------------------------------------ */
static volatile uint32_t s_echo_us;
static volatile uint16_t s_echo_rise;
static volatile bool     s_echo_high;

void hal_ultrasonic_trigger(void)
{
    /* 10 us high pulse on the trigger line. */
    hal_gpio_write(HAL_GPIO_ULTRASONIC_TRIG, true);
    hal_delay_us(10u);
    hal_gpio_write(HAL_GPIO_ULTRASONIC_TRIG, false);
}

void TA2_N_IRQHandler(void)
{
    if (TIMER_A2->CCTL[1] & CCIFG) {
        TIMER_A2->CCTL[1] &= (uint16_t)~CCIFG;
        const uint16_t now = TIMER_A2->CCR[1];
        if (!s_echo_high) {
            s_echo_rise = now;
            s_echo_high = true;
        } else {
            /* SMCLK/8 = 1.5 MHz capture clock -> ticks to us. */
            const uint16_t width = (uint16_t)(now - s_echo_rise);
            s_echo_us   = (uint32_t)((float)width / 1.5f);
            s_echo_high = false;
        }
    }
}

uint32_t hal_ultrasonic_echo_us(void)
{
    const uint32_t v = s_echo_us;
    s_echo_us = 0u;                    /* consume: one read per echo */
    return v;
}

/* ------------------------------------------------------------------ */
/* Watchdog + system                                                   */
/* ------------------------------------------------------------------ */
void hal_watchdog_init(uint32_t timeout_ms)
{
    (void)timeout_ms;
    /* ACLK-sourced, interval chosen to exceed the control period. */
    WDT_A->CTL = WDT_A_KEY | WDTCNTCL | WDTSSEL_1 | 0x03u;
}

void hal_watchdog_feed(void)
{
    WDT_A->CTL = (uint16_t)((WDT_A->CTL & 0x00FFu) | WDT_A_KEY | WDTCNTCL);
}

void hal_system_reset(void)
{
    RSTCTL->RESET_REQ = 0x0000A501u;   /* hard reset key */
    for (;;) { }
}

float hal_cpu_temp_c(void)
{
    return 25.0f;                       /* placeholder: on-die sensor via ADC14 */
}

uint32_t hal_reset_cause(void)
{
    return RSTCTL->HARDRESET_STAT;
}

#endif /* RAS_TARGET */
