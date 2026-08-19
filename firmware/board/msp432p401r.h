/**
 * @file    msp432p401r.h
 * @brief   Minimal register definitions for the TI MSP432P401R used by the
 *          bare-metal HAL back-end.
 *
 * This is a deliberately small, self-contained subset of the device header:
 * only the peripherals this firmware drives (SysTick, eUSCI I2C/SPI/UART,
 * TimerA PWM/capture, ADC14, DIO, WDT, RSTCTL) are declared. On a real build
 * you would instead include TI's <msp.h> from MSPWare/DriverLib; this header
 * lets the tree document exactly which registers matter and keeps the HAL
 * readable. Register addresses follow the MSP432P401R technical reference.
 */
#ifndef RAS_MSP432P401R_H
#define RAS_MSP432P401R_H

#include <stdint.h>

#define __IO volatile
#define __I  volatile const
#define __O  volatile

#define CPU_CLOCK_HZ   48000000u
#define SMCLK_HZ       12000000u

/* ---- Cortex-M4 SysTick ---------------------------------------------- */
typedef struct {
    __IO uint32_t CTRL;
    __IO uint32_t LOAD;
    __IO uint32_t VAL;
    __I  uint32_t CALIB;
} SysTick_Type;
#define SysTick ((SysTick_Type *)0xE000E010u)
#define SysTick_CTRL_ENABLE    (1u << 0)
#define SysTick_CTRL_TICKINT   (1u << 1)
#define SysTick_CTRL_CLKSOURCE (1u << 2)

/* ---- NVIC (subset) -------------------------------------------------- */
#define NVIC_ISER ((__IO uint32_t *)0xE000E100u)
static inline void nvic_enable_irq(uint8_t irqn)
{
    NVIC_ISER[irqn >> 5] = (uint32_t)(1u << (irqn & 0x1Fu));
}

/* ---- Clock System (CS) ---------------------------------------------- */
typedef struct {
    __IO uint32_t KEY;
    __IO uint32_t CTL0;
    __IO uint32_t CTL1;
    __IO uint32_t CTL2;
    __IO uint32_t CTL3;
    uint32_t RESERVED0[7];
    __IO uint32_t CLKEN;
    __I  uint32_t STAT;
} CS_Type;
#define CS ((CS_Type *)0x40010400u)
#define CS_KEY_VAL 0x695Au

/* ---- Digital I/O (even/odd port pairs share a struct) --------------- */
typedef struct {
    __IO uint16_t IN;      /* 0x00 */
    uint16_t RESERVED0;
    __IO uint16_t OUT;     /* 0x04 */
    uint16_t RESERVED1;
    __IO uint16_t DIR;     /* 0x08 */
    uint16_t RESERVED2;
    __IO uint16_t REN;     /* 0x0C */
    uint16_t RESERVED3;
    __IO uint16_t DS;
    uint16_t RESERVED4;
    __IO uint16_t SEL0;    /* 0x14 */
    uint16_t RESERVED5;
    __IO uint16_t SEL1;    /* 0x18 */
} DIO_PORT_Type;
#define P1 ((DIO_PORT_Type *)0x40004C00u)
#define P2 ((DIO_PORT_Type *)0x40004C02u)
#define P3 ((DIO_PORT_Type *)0x40004C20u)
#define P4 ((DIO_PORT_Type *)0x40004C22u)
#define P5 ((DIO_PORT_Type *)0x40004C40u)
#define P6 ((DIO_PORT_Type *)0x40004C42u)

/* ---- eUSCI_A (UART / SPI) ------------------------------------------- */
typedef struct {
    __IO uint16_t CTLW0;
    __IO uint16_t CTLW1;
    uint16_t RESERVED0;
    __IO uint16_t BRW;
    __IO uint16_t MCTLW;
    __IO uint16_t STATW;
    __IO uint16_t RXBUF;
    __IO uint16_t TXBUF;
    __IO uint16_t ABCTL;
    __IO uint16_t IRCTL;
    uint16_t RESERVED1[2];
    __IO uint16_t IE;
    __IO uint16_t IFG;
    __IO uint16_t IV;
} EUSCI_A_Type;
#define EUSCI_A0 ((EUSCI_A_Type *)0x40001000u)
#define EUSCI_A1 ((EUSCI_A_Type *)0x40001400u)
#define EUSCI_A2 ((EUSCI_A_Type *)0x40001800u)

/* ---- eUSCI_B (I2C / SPI) -------------------------------------------- */
typedef struct {
    __IO uint16_t CTLW0;
    __IO uint16_t CTLW1;
    uint16_t RESERVED0;
    __IO uint16_t BRW;
    __IO uint16_t STATW;
    __IO uint16_t TBCNT;
    __IO uint16_t RXBUF;
    __IO uint16_t TXBUF;
    uint16_t RESERVED1[2];
    __IO uint16_t I2COA0;
    __IO uint16_t I2COA1;
    __IO uint16_t I2COA2;
    __IO uint16_t I2COA3;
    __IO uint16_t ADDRX;
    __IO uint16_t ADDMASK;
    __IO uint16_t I2CSA;
    uint16_t RESERVED2[4];
    __IO uint16_t IE;
    __IO uint16_t IFG;
    __IO uint16_t IV;
} EUSCI_B_Type;
#define EUSCI_B0 ((EUSCI_B_Type *)0x40002000u)
#define EUSCI_B1 ((EUSCI_B_Type *)0x40002400u)

/* Shared eUSCI control bits (values per TRM). */
#define UCSWRST   (1u << 0)
#define UCSSEL_2  (2u << 6)     /* SMCLK */
#define UCSYNC    (1u << 8)
#define UCMODE_3  (3u << 9)     /* I2C mode for eUSCI_B */
#define UCMST     (1u << 11)
#define UCTR      (1u << 4)     /* I2C transmit */
#define UCTXSTT   (1u << 1)
#define UCTXSTP   (1u << 2)
#define UCTXNACK  (1u << 3)
#define UCTXIFG0  (1u << 1)
#define UCRXIFG0  (1u << 0)
#define UCNACKIFG (1u << 5)
#define UCBBUSY   (1u << 4)

/* ---- Timer_A (PWM + capture) ---------------------------------------- */
typedef struct {
    __IO uint16_t CTL;
    __IO uint16_t CCTL[7];
    __IO uint16_t R;
    __IO uint16_t CCR[7];
    __IO uint16_t EX0;
} TIMER_A_Type;
#define TIMER_A0 ((TIMER_A_Type *)0x40000000u)
#define TIMER_A1 ((TIMER_A_Type *)0x40000400u)
#define TIMER_A2 ((TIMER_A_Type *)0x40000800u)
#define TIMER_A3 ((TIMER_A_Type *)0x40000C00u)
#define TASSEL_2  (2u << 8)     /* SMCLK */
#define MC_1      (1u << 4)     /* up mode */
#define MC_2      (2u << 4)     /* continuous */
#define OUTMOD_7  (7u << 5)     /* reset/set PWM */
#define CM_3      (3u << 14)    /* capture both edges */
#define CAP       (1u << 8)
#define CCIE      (1u << 4)
#define CCIFG     (1u << 0)
#define SCS       (1u << 11)

/* ---- ADC14 ---------------------------------------------------------- */
typedef struct {
    __IO uint32_t CTL0;
    __IO uint32_t CTL1;
    __IO uint32_t LO0;
    __IO uint32_t HI0;
    uint32_t RESERVED0[14];
    __IO uint32_t MCTL[32];
    __IO uint32_t MEM[32];
    uint32_t RESERVED1[9];
    __IO uint32_t IER0;
    __IO uint32_t IER1;
    __I  uint32_t IFGR0;
    __I  uint32_t IFGR1;
    __IO uint32_t CLRIFGR0;
} ADC14_Type;
#define ADC14 ((ADC14_Type *)0x40012000u)
#define ADC14_CTL0_SC     (1u << 0)
#define ADC14_CTL0_ENC    (1u << 1)
#define ADC14_CTL0_ON     (1u << 4)
#define ADC14_CTL0_SHP    (1u << 15)
#define ADC14_CTL0_SSEL_4 (4u << 3)
#define ADC14_CTL1_RES_14 (3u << 4)

/* ---- Watchdog (WDT_A) ----------------------------------------------- */
typedef struct { __IO uint16_t CTL; } WDT_A_Type;
#define WDT_A ((WDT_A_Type *)0x4000480Cu)
#define WDT_A_KEY 0x5A00u
#define WDTHOLD   (1u << 7)
#define WDTCNTCL  (1u << 3)
#define WDTSSEL_1 (1u << 5)     /* ACLK */

/* ---- Reset Controller ----------------------------------------------- */
typedef struct {
    __IO uint32_t RESET_REQ;
    __IO uint32_t HARDRESET_STAT;
    __I  uint32_t HARDRESET_CLR;
    __I  uint32_t HARDRESET_SET;
    __I  uint32_t SOFTRESET_STAT;
} RSTCTL_Type;
#define RSTCTL ((RSTCTL_Type *)0xE0042000u)

/* IRQ numbers (subset). */
#define INT_TA0_N   9
#define INT_EUSCIA1 17
#define INT_EUSCIB0 20
#define INT_EUSCIA2 18
#define INT_ADC14   24

#endif /* RAS_MSP432P401R_H */
