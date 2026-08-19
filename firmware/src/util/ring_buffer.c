#include "util/ring_buffer.h"

bool rb_init(ring_buffer_t *rb, uint8_t *storage, uint16_t capacity)
{
    if (rb == NULL || storage == NULL || capacity == 0u) {
        return false;
    }
    if ((capacity & (uint16_t)(capacity - 1u)) != 0u) {
        return false;               /* capacity must be a power of two */
    }
    rb->buf      = storage;
    rb->capacity = capacity;
    rb->mask     = (uint16_t)(capacity - 1u);
    rb->head     = 0u;
    rb->tail     = 0u;
    rb->overruns = 0u;
    return true;
}

void rb_reset(ring_buffer_t *rb)
{
    rb->head     = 0u;
    rb->tail     = 0u;
    rb->overruns = 0u;
}

uint16_t rb_count(const ring_buffer_t *rb)
{
    return (uint16_t)((rb->head - rb->tail) & rb->mask);
}

uint16_t rb_free(const ring_buffer_t *rb)
{
    return (uint16_t)(rb->mask - rb_count(rb));
}

bool rb_empty(const ring_buffer_t *rb)
{
    return rb->head == rb->tail;
}

bool rb_full(const ring_buffer_t *rb)
{
    return rb_free(rb) == 0u;
}

bool rb_put(ring_buffer_t *rb, uint8_t byte)
{
    uint16_t next = (uint16_t)((rb->head + 1u) & rb->mask);
    if (next == rb->tail) {
        rb->overruns++;             /* drop newest, keep the stream aligned */
        return false;
    }
    rb->buf[rb->head] = byte;
    rb->head = next;
    return true;
}

bool rb_get(ring_buffer_t *rb, uint8_t *byte)
{
    if (rb->head == rb->tail) {
        return false;
    }
    *byte    = rb->buf[rb->tail];
    rb->tail = (uint16_t)((rb->tail + 1u) & rb->mask);
    return true;
}

uint16_t rb_write(ring_buffer_t *rb, const uint8_t *data, uint16_t len)
{
    uint16_t n = 0u;
    while (n < len && rb_put(rb, data[n])) {
        n++;
    }
    return n;
}

uint16_t rb_read(ring_buffer_t *rb, uint8_t *data, uint16_t len)
{
    uint16_t n = 0u;
    while (n < len && rb_get(rb, &data[n])) {
        n++;
    }
    return n;
}
