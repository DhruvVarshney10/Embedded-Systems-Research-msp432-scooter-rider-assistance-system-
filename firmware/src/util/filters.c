#include "util/filters.h"
#include "util/mathutil.h"

#include <stddef.h>

void lpf1_init(lpf1_t *f, float cutoff_hz, float dt_s)
{
    /* alpha = dt / (RC + dt), RC = 1 / (2*pi*fc) */
    const float rc = 1.0f / (2.0f * RAS_PI * ras_maxf(cutoff_hz, 0.001f));
    f->alpha  = dt_s / (rc + dt_s);
    f->y      = 0.0f;
    f->primed = false;
}

void lpf1_reset(lpf1_t *f)
{
    f->y      = 0.0f;
    f->primed = false;
}

float lpf1_update(lpf1_t *f, float x)
{
    if (!f->primed) {
        f->y      = x;              /* avoid a start-up ramp from zero */
        f->primed = true;
    } else {
        f->y += f->alpha * (x - f->y);
    }
    return f->y;
}

void hpf1_init(hpf1_t *f, float cutoff_hz, float dt_s)
{
    const float rc = 1.0f / (2.0f * RAS_PI * ras_maxf(cutoff_hz, 0.001f));
    f->alpha  = rc / (rc + dt_s);
    f->y      = 0.0f;
    f->x_prev = 0.0f;
    f->primed = false;
}

float hpf1_update(hpf1_t *f, float x)
{
    if (!f->primed) {
        f->primed = true;
        f->x_prev = x;
        f->y      = 0.0f;
        return 0.0f;
    }
    f->y      = f->alpha * (f->y + x - f->x_prev);
    f->x_prev = x;
    return f->y;
}

void slew_init(slew_t *s, float initial, float rate_per_s, float dt_s)
{
    s->value     = initial;
    s->max_delta = ras_maxf(rate_per_s * dt_s, 0.0f);
}

float slew_update(slew_t *s, float target)
{
    const float delta = target - s->value;
    if (delta > s->max_delta) {
        s->value += s->max_delta;
    } else if (delta < -s->max_delta) {
        s->value -= s->max_delta;
    } else {
        s->value = target;
    }
    return s->value;
}

void median_init(median_t *m, uint8_t size)
{
    if (size > MEDIAN_MAX_WINDOW) {
        size = MEDIAN_MAX_WINDOW;
    }
    if ((size & 1u) == 0u) {
        size = (uint8_t)(size + 1u);   /* keep the window odd */
    }
    m->size  = size;
    m->count = 0u;
    m->idx   = 0u;
    for (uint8_t i = 0u; i < MEDIAN_MAX_WINDOW; i++) {
        m->window[i] = 0.0f;
    }
}

float median_update(median_t *m, float x)
{
    float sorted[MEDIAN_MAX_WINDOW];

    m->window[m->idx] = x;
    m->idx = (uint8_t)((m->idx + 1u) % m->size);
    if (m->count < m->size) {
        m->count++;
    }

    for (uint8_t i = 0u; i < m->count; i++) {
        sorted[i] = m->window[i];
    }
    /* Insertion sort: window is <= 7 elements, this is the cheapest option. */
    for (uint8_t i = 1u; i < m->count; i++) {
        const float key = sorted[i];
        int8_t j = (int8_t)(i - 1);
        while (j >= 0 && sorted[j] > key) {
            sorted[j + 1] = sorted[j];
            j--;
        }
        sorted[j + 1] = key;
    }
    return sorted[m->count / 2u];
}

void hysteresis_init(hysteresis_t *h, float on_thresh, float off_thresh)
{
    h->on_thresh  = on_thresh;
    h->off_thresh = off_thresh;
    h->latched    = false;
}

bool hysteresis_update(hysteresis_t *h, float x)
{
    if (h->latched) {
        if (x < h->off_thresh) {
            h->latched = false;
        }
    } else {
        if (x >= h->on_thresh) {
            h->latched = true;
        }
    }
    return h->latched;
}
