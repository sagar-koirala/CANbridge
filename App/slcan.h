/**
 * @file slcan.h
 * @brief SLCAN (Lawicel) protocol parser and encoder.
 * @author sagar-koirala
 */

#ifndef SLCAN_H
#define SLCAN_H

#include <stdint.h>
#include <stdbool.h>
#include <stddef.h>
#include "can_driver.h"

typedef enum {
    SLCAN_STATE_CLOSED,
    SLCAN_STATE_OPEN
} slcan_state_t;

typedef int (*slcan_write_fn_t)(const uint8_t *data, size_t len);

void slcan_init(slcan_write_fn_t write_fn);
void slcan_set_pre_open_callback(void (*callback)(void));
void slcan_set_autobaud_callback(can_bitrate_t (*callback)(void));
void slcan_process_byte(uint8_t c);
int slcan_encode_frame(const can_frame_t *frame, char *buf, size_t max_len);
void slcan_set_state(slcan_state_t state);
slcan_state_t slcan_get_state(void);
void slcan_set_bitrate(can_bitrate_t bitrate);

#endif /* SLCAN_H */
