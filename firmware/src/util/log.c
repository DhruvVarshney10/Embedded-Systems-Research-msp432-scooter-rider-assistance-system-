#include "util/log.h"

#include <stdarg.h>
#include <stdbool.h>

static log_sink_fn s_sink;
static log_level_t s_level = LOG_LEVEL_INFO;
static uint32_t  (*s_now_ms)(void);

static const char *const k_tag[] = { "", "E", "W", "I", "D" };

void log_init(log_sink_fn sink, log_level_t level)
{
    s_sink  = sink;
    s_level = level;
}

void log_set_level(log_level_t level) { s_level = level; }
log_level_t log_get_level(void)       { return s_level; }
void log_set_time_source(uint32_t (*now_ms)(void)) { s_now_ms = now_ms; }

static void emit(const char *s, size_t n)
{
    if (s_sink != NULL && n != 0u) {
        s_sink(s, n);
    }
}

static void emit_str(const char *s)
{
    size_t n = 0u;
    while (s[n] != '\0') {
        n++;
    }
    emit(s, n);
}

static void emit_uint(uint32_t v, uint32_t base, int8_t width, char pad)
{
    char     tmp[12];
    int8_t   i = 0;
    if (v == 0u) {
        tmp[i++] = '0';
    }
    while (v != 0u && i < (int8_t)sizeof(tmp)) {
        const uint32_t digit = v % base;
        tmp[i++] = (char)((digit < 10u) ? ('0' + digit) : ('a' + digit - 10u));
        v /= base;
    }
    while (i < width) {
        tmp[i++] = pad;
    }
    while (i-- > 0) {
        emit(&tmp[i], 1u);
    }
}

static void emit_int(int32_t v)
{
    if (v < 0) {
        emit("-", 1u);
        emit_uint((uint32_t)(-(int64_t)v), 10u, 0, '0');
    } else {
        emit_uint((uint32_t)v, 10u, 0, '0');
    }
}

/* Fixed 3-decimal float printing; avoids pulling in the full printf float
 * machinery, which alone is larger than this whole module. */
static void emit_float(double dv)
{
    float v = (float)dv;
    if (v < 0.0f) {
        emit("-", 1u);
        v = -v;
    }
    if (v > 2.0e9f) {
        emit_str("inf");
        return;
    }
    const uint32_t whole = (uint32_t)v;
    const uint32_t frac  = (uint32_t)((v - (float)whole) * 1000.0f + 0.5f);
    emit_uint(whole, 10u, 0, '0');
    emit(".", 1u);
    emit_uint((frac > 999u) ? 999u : frac, 10u, 3, '0');
}

void log_printf(log_level_t level, const char *fmt, ...)
{
    if (level > s_level || s_sink == NULL) {
        return;
    }

    emit("[", 1u);
    if (s_now_ms != NULL) {
        emit_uint(s_now_ms(), 10u, 0, '0');
    } else {
        emit("-", 1u);
    }
    emit("][", 2u);
    emit_str(k_tag[level]);
    emit("] ", 2u);

    va_list ap;
    va_start(ap, fmt);
    for (const char *p = fmt; *p != '\0'; p++) {
        if (*p != '%') {
            emit(p, 1u);
            continue;
        }
        p++;
        switch (*p) {
        case 'd': emit_int(va_arg(ap, int32_t));                     break;
        case 'u': emit_uint(va_arg(ap, uint32_t), 10u, 0, '0');      break;
        case 'x': emit_uint(va_arg(ap, uint32_t), 16u, 0, '0');      break;
        case 'f': emit_float(va_arg(ap, double));                    break;
        case 's': emit_str(va_arg(ap, const char *));                break;
        case 'c': { char c = (char)va_arg(ap, int); emit(&c, 1u); }  break;
        case '%': emit("%", 1u);                                     break;
        case '\0': p--;                                              break;
        default:  emit(p, 1u);                                       break;
        }
    }
    va_end(ap);
    emit("\r\n", 2u);
}
