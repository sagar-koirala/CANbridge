/**
 * @file panda_encode.h
 * @brief Panda/canserver binary protocol encoder.
 * @author sagar-koirala
 */

#ifndef PANDA_ENCODE_H
#define PANDA_ENCODE_H

#include <stdint.h>
#include <stddef.h>
#include "can_driver.h"

/**
 * @brief Encode a CAN frame into Panda binary format
 * @param frame Source CAN frame
 * @param buffer Output byte buffer
 * @param max_len Buffer capacity
 * @return Size of encoded frame in bytes, or -1 on error
 */
int panda_encode_frame(const can_frame_t *frame, uint8_t *buffer, size_t max_len);

#endif /* PANDA_ENCODE_H */
