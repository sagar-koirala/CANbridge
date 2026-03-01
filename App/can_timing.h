/**
 * @file can_timing.h
 * @brief CAN bit timing parameter calculation
 * @author sagar-koirala
 */

#ifndef CAN_TIMING_H
#define CAN_TIMING_H

#include <stdint.h>
#include "can_driver.h"

/* CAN bit timing parameters */
typedef struct {
    uint16_t prescaler; /* Baud rate prescaler value (1–1024), written directly to BTR.BRP+1 */
    uint8_t  bs1;       /* Phase Seg1 raw TQ count minus 1, range [0, BS1_MAX-1]. Assign directly to HAL Init.TimeSeg1. */
    uint8_t  bs2;       /* Phase Seg2 raw TQ count minus 1, range [0, BS2_MAX-1]. Assign directly to HAL Init.TimeSeg2. */
    uint8_t  sjw;       /* Sync Jump Width raw TQ count minus 1, range [0, 3]. Assign directly to HAL Init.SyncJumpWidth. */
} can_timing_config_t;

/**
 * @brief Compute timing parameters for a given bit rate and APB1 clock
 */
int can_timing_compute(can_bitrate_t bitrate, uint32_t apb1_clock, can_timing_config_t *config);

#endif /* CAN_TIMING_H */
