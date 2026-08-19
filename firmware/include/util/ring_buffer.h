/**
 * @file    ring_buffer.h
 * @brief   Single-producer / single-consumer byte FIFO used by every UART.
 *
 * Lock-free for the ISR-producer / task-consumer case: head is written only by
 * the producer, tail only by the consumer, and the capacity is a power of two
 * so the wrap is a mask rather than a modulo.
 */
#ifndef RAS_RING_BUFFER_H
#define RAS_RING_BUFFER_H

#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>

typedef struct {
    uint8_t          *buf;
    uint16_t          capacity;   /**< Power of two. */
    uint16_t          mask;
    volatile uint16_t head;       /**< Producer index. */
    volatile uint16_t tail;       /**< Consumer index. */
    volatile uint32_t overruns;
} ring_buffer_t;

/** Bind storage to a ring buffer. @p capacity must be a power of two. */
bool     rb_init(ring_buffer_t *rb, uint8_t *storage, uint16_t capacity);
void     rb_reset(ring_buffer_t *rb);
bool     rb_put(ring_buffer_t *rb, uint8_t byte);
bool     rb_get(ring_buffer_t *rb, uint8_t *byte);
uint16_t rb_write(ring_buffer_t *rb, const uint8_t *data, uint16_t len);
uint16_t rb_read(ring_buffer_t *rb, uint8_t *data, uint16_t len);
uint16_t rb_count(const ring_buffer_t *rb);
uint16_t rb_free(const ring_buffer_t *rb);
bool     rb_empty(const ring_buffer_t *rb);
bool     rb_full(const ring_buffer_t *rb);

#endif /* RAS_RING_BUFFER_H */
