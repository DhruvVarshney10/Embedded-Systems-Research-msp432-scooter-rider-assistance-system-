/**
 * @file    main.c
 * @brief   On-target entry point for the MSP432 rider-assistance firmware.
 *
 * Bring up the system, register the rate-group tasks, and hand control to the
 * never-returning scheduler loop. All the interesting behaviour lives in
 * rider_system.c and its subsystems; this file only exists to be the reset
 * vector's destination.
 */
#include "app/rider_system.h"
#include "hal/hal.h"

/* The application object is static so it lives in .bss, not on the (small)
 * startup stack. */
static rider_system_t g_system;

int main(void)
{
    hal_irq_disable();
    const bool armed = rider_system_init(&g_system);
    rider_system_setup_tasks(&g_system);
    hal_irq_enable();

    (void)armed;   /* An un-armed system still runs; it just holds the safe
                    * state and keeps reporting FAULT/INIT until POST passes. */
    rider_system_run(&g_system);
    return 0;      /* unreachable */
}
