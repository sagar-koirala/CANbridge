/**
 * @file can_bridge.h
 * @brief Main FreeRTOS task orchestration for CANbridge.
 * @author sagar-koirala
 */

#ifndef CAN_BRIDGE_H
#define CAN_BRIDGE_H

#include "FreeRTOS.h"
#include "nvs.h"

/**
 * @brief Initialize all software resources and start application tasks.
 */
void can_bridge_init(void);

/**
 * @brief Notify the CAN TX task from the ISR that a hardware mailbox has become free.
 */
void can_bridge_notify_tx_complete_from_isr(BaseType_t *pxHigherPriorityTaskWoken);

/**
 * @brief Get a read-only pointer to the active runtime configuration.
 */
const nvs_config_t* can_bridge_get_config(void);

/**
 * @brief Get a mutable pointer to the active runtime configuration.
 */
nvs_config_t* can_bridge_get_mutable_config(void);

#endif /* CAN_BRIDGE_H */
