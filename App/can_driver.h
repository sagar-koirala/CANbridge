/**
 * @file can_driver.h
 * @brief STM32 bxCAN hardware abstraction layer with asynchronous RX queue.
 * @author sagar-koirala
 */

#ifndef CAN_DRIVER_H
#define CAN_DRIVER_H

#include "stm32l4xx_hal.h"
#include <stdbool.h>
#include <stdint.h>

/**
 * @brief Unified CAN frame structure for driver and application layers.
 */
typedef struct {
    uint32_t id;            /*!< Standard or Extended identifier */
    bool is_extended;       /*!< True if identifier is 29-bit */
    bool is_rtr;            /*!< True if frame is a Remote Transmission Request */
    uint8_t dlc;            /*!< Data Length Code (0-8) */
    uint8_t data[8];        /*!< Payload data bytes */
    uint32_t timestamp;     /*!< Hardware or HAL tick timestamp at reception */
} can_frame_t;

/**
 * @brief Initialize software resources and configure hardware acceptance filters.
 * @return 0 on success, -1 on configuration error.
 */
int can_driver_init(void);

/**
 * @brief Start the CAN peripheral and enable reception interrupts.
 * @return 0 on success, -1 on HAL error.
 */
int can_driver_start(void);

/**
 * @brief Stop the CAN peripheral and disable interrupts.
 * @return 0 on success, -1 on HAL error.
 */
int can_driver_stop(void);

/**
 * @brief Pop a received frame from the internal asynchronous RX queue.
 * @param frame Pointer to structure where frame data will be copied.
 * @return 0 if a frame was read, -1 if the queue is empty.
 */
int can_driver_read(can_frame_t *frame);

#endif /* CAN_DRIVER_H */
