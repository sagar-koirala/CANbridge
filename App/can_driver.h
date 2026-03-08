/**
 * @file can_driver.h
 * @brief STM32 bxCAN HAL wrapper with FreeRTOS queue integration.
 * @author sagar-koirala
 */

#ifndef CAN_DRIVER_H
#define CAN_DRIVER_H

#include "stm32l4xx_hal.h"
#include <stdbool.h>
#include <stdint.h>

#include "FreeRTOS.h"
#include "queue.h"

/**
 * @brief CAN Bitrate enumeration
 */
typedef enum {
    CAN_BITRATE_10K = 0,    /*!< 10 kbit/s */
    CAN_BITRATE_20K = 1,    /*!< 20 kbit/s */
    CAN_BITRATE_50K = 2,    /*!< 50 kbit/s */
    CAN_BITRATE_100K = 3,   /*!< 100 kbit/s */
    CAN_BITRATE_125K = 4,   /*!< 125 kbit/s */
    CAN_BITRATE_250K = 5,   /*!< 250 kbit/s */
    CAN_BITRATE_500K = 6,   /*!< 500 kbit/s */
    CAN_BITRATE_800K = 7,   /*!< 800 kbit/s */
    CAN_BITRATE_1000K = 8,  /*!< 1 Mbit/s */
    CAN_BITRATE_UNKNOWN = 0xFF /*!< Bitrate detection failed/unknown */
} can_bitrate_t;

/**
 * @brief CAN Operating Mode enumeration
 */
typedef enum {
    CAN_OPMODE_NORMAL,      /*!< Standard CAN communication */
    CAN_OPMODE_LISTEN_ONLY, /*!< Silent mode (Monitor only) */
    CAN_OPMODE_LOOPBACK     /*!< Internal loopback for testing */
} can_mode_t;

/**
 * @brief SLCAN Status Flags (Mapped from ESR)
 */
#define CAN_STATUS_WARNING   0x01
#define CAN_STATUS_PASSIVE   0x02
#define CAN_STATUS_BUS_OFF   0x04

/**
 * @brief Unified CAN frame structure
 */
typedef struct {
    uint32_t id;            /*!< Standard or Extended identifier */
    bool is_extended;       /*!< True if identifier is 29-bit */
    bool is_rtr;            /*!< True if frame is a Remote Transmission Request */
    uint8_t dlc;            /*!< Data Length Code (0-8) */
    uint8_t data[8];        /*!< Payload data bytes */
    uint32_t timestamp;     /*!< System tick at time of reception */
    } can_frame_t;

/**
 * @brief Initialize one-time software resources (FreeRTOS static queues) and apply initial filters.
 * @note This function should be called exactly once at system boot before the scheduler starts.
 * @return 0 on success, -1 on failure.
 */
int can_driver_init(void);

/**
 * @brief Configure CAN hardware timing and mode dynamically at runtime.
 * @note Reconfigures physical registers (executes full bxCAN DeInit/Init) and re-applies
 *       filters to the hardware, without touching or re-creating FreeRTOS queues.
 * @param bitrate Target bitrate enum.
 * @param mode Normal, Listen-Only, or Loopback.
 * @return 0 on success, -1 if configuration failed.
 */
int can_driver_configure(can_bitrate_t bitrate, can_mode_t mode);

/**
 * @brief Start the CAN peripheral and enable reception interrupts.
 * @return 0 on success, -1 if HAL error occurred.
 */
int can_driver_start(void);

/**
 * @brief Stop the CAN peripheral and disable interrupts.
 * @return 0 on success, -1 if HAL error occurred.
 */
int can_driver_stop(void);

/**
 * @brief Check if the CAN peripheral is currently active.
 * @return true if started, false if stopped.
 */
bool can_driver_is_started(void);

/**
 * @brief Pop a received frame from the internal RX queue.
 * @param frame Pointer to target structure where frame data will be copied.
 * @return 0 if a frame was read, -1 if the queue is empty.
 */
int can_driver_read(can_frame_t *frame);

/**
 * @brief Transmit a CAN frame.
 * @param frame Pointer to frame data.
 * @return 0 on success, -1 on failure/busy.
 */
int can_driver_transmit(const can_frame_t *frame);

/**
 * @brief Get status flags for SLCAN 'F' command.
 * @return Byte representing CAN error states.
 */
uint8_t can_driver_get_status_flags(void);

/**
 * @brief Reset internal drop counters.
 */
void can_driver_reset_counters(void);

/**
 * @brief Get the number of dropped RX frames due to queue overflow.
 * @return Count of dropped frames.
 */
uint32_t can_driver_get_rx_drop_count(void);

/**
 * @brief Get the handle for the internal CAN RX queue.
 * @return QueueHandle_t.
 */
QueueHandle_t can_driver_get_rx_queue(void);

/**
 * @brief Get the handle for the internal CAN TX queue.
 * @return QueueHandle_t.
 */
QueueHandle_t can_driver_get_tx_queue(void);

#endif /* CAN_DRIVER_H */
