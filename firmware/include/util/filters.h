/**
 * @file    filters.h
 * @brief   Small fixed-cost signal-conditioning blocks used before fusion.
 */
#ifndef RAS_FILTERS_H
#define RAS_FILTERS_H

#include <stdbool.h>
#include <stdint.h>

/** First-order IIR low-pass, y += alpha * (x - y). */
typedef struct {
    float y;
    float alpha;
    bool  primed;
} lpf1_t;

void  lpf1_init(lpf1_t *f, float cutoff_hz, float dt_s);
void  lpf1_reset(lpf1_t *f);
float lpf1_update(lpf1_t *f, float x);

/** First-order high-pass built from the same time constant. */
typedef struct {
    float y, x_prev;
    float alpha;
    bool  primed;
} hpf1_t;

void  hpf1_init(hpf1_t *f, float cutoff_hz, float dt_s);
float hpf1_update(hpf1_t *f, float x);

/** Rate limiter (slew clamp) for actuator commands. */
typedef struct {
    float value;
    float max_delta;   /**< Maximum change per update() call. */
} slew_t;

void  slew_init(slew_t *s, float initial, float rate_per_s, float dt_s);
float slew_update(slew_t *s, float target);

/** Odd-length running median, kills ultrasonic drop-outs and speckle. */
#define MEDIAN_MAX_WINDOW 7u
typedef struct {
    float   window[MEDIAN_MAX_WINDOW];
    uint8_t size;
    uint8_t count;
    uint8_t idx;
} median_t;

void  median_init(median_t *m, uint8_t size);
float median_update(median_t *m, float x);

/** Deadband with hysteresis: latches once |x| crosses @p on, releases at @p off. */
typedef struct {
    float on_thresh;
    float off_thresh;
    bool  latched;
} hysteresis_t;

void hysteresis_init(hysteresis_t *h, float on_thresh, float off_thresh);
bool hysteresis_update(hysteresis_t *h, float x);

#endif /* RAS_FILTERS_H */
