#include "app/scheduler.h"

#include <stddef.h>

void scheduler_init(scheduler_t *s, uint32_t (*now_us)(void))
{
    s->count        = 0u;
    s->tick         = 0u;
    s->idle_counter = 0u;
    s->now_us       = now_us;
}

bool scheduler_add(scheduler_t *s, const char *name, task_fn fn, void *ctx,
                   uint16_t period_ticks, uint16_t budget_us)
{
    if (s->count >= SCHED_MAX_TASKS || fn == NULL || period_ticks == 0u) {
        return false;
    }
    sched_task_t *t = &s->tasks[s->count++];
    t->fn           = fn;
    t->ctx          = ctx;
    t->name         = name;
    t->period_ticks = period_ticks;
    t->budget_us    = budget_us;
    t->next_tick    = period_ticks;
    t->runs         = 0u;
    t->overruns     = 0u;
    t->max_exec_us  = 0u;
    t->last_exec_us = 0u;
    return true;
}

void scheduler_tick(scheduler_t *s)
{
    s->tick++;
}

uint8_t scheduler_run(scheduler_t *s)
{
    const uint32_t now = s->tick;
    uint8_t executed   = 0u;

    for (uint8_t i = 0u; i < s->count; i++) {
        sched_task_t *t = &s->tasks[i];
        /* Signed compare survives the 32-bit tick wrap. */
        if ((int32_t)(now - t->next_tick) >= 0) {
            const uint32_t start = (s->now_us != NULL) ? s->now_us() : 0u;
            t->fn(t->ctx);
            const uint32_t dur = (s->now_us != NULL) ? (s->now_us() - start) : 0u;

            t->last_exec_us = dur;
            if (dur > t->max_exec_us) {
                t->max_exec_us = dur;
            }
            if (t->budget_us != 0u && dur > t->budget_us) {
                t->overruns++;
            }
            t->runs++;
            t->next_tick += t->period_ticks;
            /* If we fell far behind, resynchronise rather than burst-catching. */
            if ((int32_t)(now - t->next_tick) >= 0) {
                t->next_tick = now + t->period_ticks;
            }
            executed++;
        }
    }
    if (executed == 0u) {
        s->idle_counter++;
    }
    return executed;
}
