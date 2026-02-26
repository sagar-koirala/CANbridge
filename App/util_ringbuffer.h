/**
 * @file util_ringbuffer.h
 * @brief Simple byte-level ring buffer for single-producer single-consumer scenarios.
 * 
 * Thread-safety model: Single-Producer Single-Consumer (SPSC) only.
 * Safety is guaranteed by two properties of Cortex-M4:
 *   1. 32-bit aligned reads and writes to `head` and `tail` are atomic.
 *   2. Only one side modifies each index: the producer writes `head`,
 *      the consumer writes `tail`. Neither reads the index it writes.
 * Adding a second producer or consumer breaks this guarantee and requires
 * a mutex or critical section. Do not use these buffers in MPMC patterns.
 * 
 * @author sagar-koirala
 */

#ifndef UTIL_RINGBUFFER_H
#define UTIL_RINGBUFFER_H

#include <stdint.h>
#include <stddef.h>
#include <stdbool.h>

/**
 * @brief Ring buffer context
 */
typedef struct {
    uint8_t *buf;
    size_t   size;       /* Total memory capacity */
    volatile size_t head; /* Next write index */
    volatile size_t tail; /* Next read index */
} ring_buffer_t;

void ring_buffer_init(ring_buffer_t *rb, uint8_t *mem, size_t size);
bool ring_buffer_put(ring_buffer_t *rb, uint8_t byte);
bool ring_buffer_get(ring_buffer_t *rb, uint8_t *byte);
size_t ring_buffer_write(ring_buffer_t *rb, const uint8_t *data, size_t len);
bool ring_buffer_is_empty(const ring_buffer_t *rb);
size_t ring_buffer_available(const ring_buffer_t *rb);

#endif /* UTIL_RINGBUFFER_H */
