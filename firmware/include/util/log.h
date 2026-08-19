/**
 * @file    log.h
 * @brief   Severity-filtered logging with a pluggable byte sink.
 *
 * The sink is injected (UART on target, stdout in host tests) so that no
 * logic module has a link-time dependency on a peripheral driver.
 */
#ifndef RAS_LOG_H
#define RAS_LOG_H

#include <stddef.h>
#include <stdint.h>

typedef enum {
    LOG_LEVEL_NONE = 0,
    LOG_LEVEL_ERROR,
    LOG_LEVEL_WARN,
    LOG_LEVEL_INFO,
    LOG_LEVEL_DEBUG
} log_level_t;

typedef void (*log_sink_fn)(const char *data, size_t len);

void        log_init(log_sink_fn sink, log_level_t level);
void        log_set_level(log_level_t level);
log_level_t log_get_level(void);
void        log_set_time_source(uint32_t (*now_ms)(void));

/** printf-style; supports %d %u %x %s %c %f (and %%). */
void log_printf(log_level_t level, const char *fmt, ...);

#define LOG_E(...) log_printf(LOG_LEVEL_ERROR, __VA_ARGS__)
#define LOG_W(...) log_printf(LOG_LEVEL_WARN,  __VA_ARGS__)
#define LOG_I(...) log_printf(LOG_LEVEL_INFO,  __VA_ARGS__)
#define LOG_D(...) log_printf(LOG_LEVEL_DEBUG, __VA_ARGS__)

#endif /* RAS_LOG_H */
