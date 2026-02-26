/**
 * @file util_ringbuffer.c
 * @brief Thread-safe byte-level ring buffer implementation
 * @author sagar-koirala
 */

#include "util_ringbuffer.h"
#include <string.h>

/**
 * @brief Initialize ring buffer structure
 * @param rb Pointer to structure
 * @param mem Pointer to pre-allocated memory
 * @param size Capacity in bytes
 */
void ring_buffer_init(ring_buffer_t *rb, uint8_t *mem, size_t size)
{
    rb->buf  = mem;
    rb->size = size;
    rb->head = 0;
    rb->tail = 0;
}

/**
 * @brief Push a single byte into the buffer
 * @return true if successful, false if full
 */
bool ring_buffer_put(ring_buffer_t *rb, uint8_t byte)
{
    size_t next = (rb->head + 1) % rb->size;
    if (next == rb->tail) {
        return false;
    }
    rb->buf[rb->head] = byte;
    rb->head = next;
    return true;
}

/**
 * @brief Pop a single byte from the buffer
 * @return true if successful, false if empty
 */
bool ring_buffer_get(ring_buffer_t *rb, uint8_t *byte)
{
    if (rb->head == rb->tail) {
        return false;
    }
    *byte = rb->buf[rb->tail];
    rb->tail = (rb->tail + 1) % rb->size;
    return true;
}

/**
 * @brief Write multiple bytes to the buffer (optimised with memcpy)
 * @return Actual bytes written
 */
size_t ring_buffer_write(ring_buffer_t *rb, const uint8_t *data, size_t len)
{
    size_t available = rb->size - 1;
    size_t h = rb->head;
    size_t t = rb->tail;

    if (h >= t) {
        available -= (h - t);
    } else {
        available -= (rb->size - t + h);
    }

    if (len > available) {
        len = available;
    }

    if (len == 0) {
        return 0;
    }

    size_t space_to_end = rb->size - h;
    if (len <= space_to_end) {
        memcpy(&rb->buf[h], data, len);
    } else {
        memcpy(&rb->buf[h], data, space_to_end);
        memcpy(&rb->buf[0], data + space_to_end, len - space_to_end);
    }

    rb->head = (h + len) % rb->size;
    return len;
}

/**
 * @brief Check if buffer is empty
 */
bool ring_buffer_is_empty(const ring_buffer_t *rb)
{
    return (rb->head == rb->tail);
}

/**
 * @brief Return number of bytes currently available to read
 */
size_t ring_buffer_available(const ring_buffer_t *rb)
{
    size_t h = rb->head;
    size_t t = rb->tail;
    if (h >= t) {
        return h - t;
    }
    return rb->size - t + h;
}
