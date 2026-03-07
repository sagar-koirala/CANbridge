/**
 * @file can_bridge.h
 * @brief Main FreeRTOS task orchestration for CANbridge.
 * @author sagar-koirala
 */

#ifndef CAN_BRIDGE_H
#define CAN_BRIDGE_H

#include "FreeRTOS.h"

/**
 * @brief Initialize all software resources and start application tasks.
 */
void can_bridge_init(void);

/**
 * @brief Notify the CAN TX task from the ISR that a hardware mailbox has become free.
 */
void can_bridge_notify_tx_complete_from_isr(BaseType_t *pxHigherPriorityTaskWoken);

#endif /* CAN_BRIDGE_H */
