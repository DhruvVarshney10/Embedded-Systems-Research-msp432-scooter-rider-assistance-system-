/**
 * @file    scheduler.h
 * @brief   Minimal cooperative rate-group scheduler.
 *
 * A single 1 kHz tick drives a table of periodic tasks, each with its own
 * period and a run-time budget it is expected to stay within. The scheduler is
 * cooperative (no preemption): every task must run to completion quickly, which
 * suits a hard real-time control loop where jitter from context switches is
 * worse than the simplicity cost. Overrun accounting feeds the health monitor.
 */
#ifndef RAS_SCHEDULER_H
#define RAS_SCHEDULER_H

#include <stdbool.h>
#include <stdint.h>

typedef void (*task_fn)(void *ctx);

typedef struct {
    task_fn      fn;
    void        *ctx;
    const char  *name;
    uint16_t     period_ticks;
    uint16_t     budget_us;      /**< Soft budget for overrun detection. */
    uint32_t     next_tick;
    uint32_t     runs;
    uint32_t     overruns;
    uint32_t     max_exec_us;
    uint32_t     last_exec_us;
} sched_task_t;

#define SCHED_MAX_TASKS 8u

typedef struct {
    sched_task_t tasks[SCHED_MAX_TASKS];
    uint8_t      count;
    volatile uint32_t tick;      /**< Advanced by the SysTick ISR. */
    uint32_t     idle_counter;
    uint32_t   (*now_us)(void);  /**< Injected time source for exec timing. */
} scheduler_t;

void scheduler_init(scheduler_t *s, uint32_t (*now_us)(void));
bool scheduler_add(scheduler_t *s, const char *name, task_fn fn, void *ctx,
                   uint16_t period_ticks, uint16_t budget_us);
/** Call from the SysTick ISR (or the sim tick). */
void scheduler_tick(scheduler_t *s);
/** Run any due tasks; call from the main loop. Returns tasks executed. */
uint8_t scheduler_run(scheduler_t *s);

#endif /* RAS_SCHEDULER_H */
