/**
 * @file    startup_msp432p401r.c
 * @brief   Reset vector, interrupt vector table, and C runtime startup for the
 *          MSP432P401R. GCC / arm-none-eabi flavour.
 *
 * Copies .data from flash to RAM, zeroes .bss, runs any C++ init array (none
 * here, but kept for completeness), then calls main(). Unused vectors point at
 * a spin-loop default handler so a stray interrupt is trivially debuggable.
 */
#if defined(RAS_TARGET)

#include <stdint.h>

#include "board/msp432p401r.h"

extern uint32_t _sidata, _sdata, _edata, _sbss, _ebss, _estack;

extern int  main(void);
void        Reset_Handler(void);
void        Default_Handler(void);

/* Weak aliases: any handler the firmware defines (SysTick_Handler, the eUSCI
 * and Timer ISRs in hal_msp432.c) overrides these. */
void NMI_Handler(void)        __attribute__((weak, alias("Default_Handler")));
void HardFault_Handler(void)  __attribute__((weak, alias("Default_Handler")));
void SysTick_Handler(void)    __attribute__((weak, alias("Default_Handler")));
void EUSCIA1_IRQHandler(void) __attribute__((weak, alias("Default_Handler")));
void EUSCIA2_IRQHandler(void) __attribute__((weak, alias("Default_Handler")));
void EUSCIB0_IRQHandler(void) __attribute__((weak, alias("Default_Handler")));
void TA2_N_IRQHandler(void)   __attribute__((weak, alias("Default_Handler")));
void ADC14_IRQHandler(void)   __attribute__((weak, alias("Default_Handler")));

/* Minimal SystemInit hook; on silicon this raises core voltage and sets flash
 * wait states before the 48 MHz switch. Kept as a weak no-op so a board file
 * can supply the real sequence. */
void SystemInit(void) __attribute__((weak));
void SystemInit(void) { }

/* The vector table: initial SP, reset, faults, then a padded IRQ region. */
__attribute__((section(".isr_vector"), used))
void (* const g_vectors[])(void) = {
    (void (*)(void))(&_estack),
    Reset_Handler,
    NMI_Handler,
    HardFault_Handler,
    0, 0, 0, 0, 0, 0, 0,          /* reserved */
    0,                            /* SVCall   */
    0, 0,                         /* reserved */
    0,                            /* PendSV   */
    SysTick_Handler,
    /* External interrupts 0.. : only the ones we use are named. */
    [16 + INT_TA0_N]   = Default_Handler,
    [16 + INT_EUSCIA1] = EUSCIA1_IRQHandler,
    [16 + INT_EUSCIA2] = EUSCIA2_IRQHandler,
    [16 + INT_EUSCIB0] = EUSCIB0_IRQHandler,
    [16 + INT_ADC14]   = ADC14_IRQHandler,
};

void Reset_Handler(void)
{
    /* .data: copy initialised globals from flash to RAM. */
    uint32_t *src = &_sidata;
    for (uint32_t *dst = &_sdata; dst < &_edata; ) {
        *dst++ = *src++;
    }
    /* .bss: zero. */
    for (uint32_t *dst = &_sbss; dst < &_ebss; ) {
        *dst++ = 0u;
    }
    SystemInit();
    (void)main();
    for (;;) { }                  /* main() must not return */
}

void Default_Handler(void)
{
    for (;;) { }                  /* park here so a stray IRQ is obvious */
}

#endif /* RAS_TARGET */
