/**
 * @file can_driver.c
 * @brief STM32 bxCAN driver implementation with FreeRTOS queue buffering.
 * 
 * This module wraps the STM32 HAL CAN interface to provide an asynchronous, 
 * queue-based reception mechanism. It decouples high-frequency CAN interrupts
 * from application-level processing.
 * 
 * @author sagar-koirala
 */

#include "can_driver.h"
#include "FreeRTOS.h"
#include "queue.h"

/* Handle for the global CAN peripheral instance */
extern CAN_HandleTypeDef hcan1;

/* 
 * Asynchronous RX Buffer
 * Buffers received frames until the application layer is ready to process them.
 */
#define CAN_RX_QUEUE_LEN 32
static QueueHandle_t can_rx_queue;
static StaticQueue_t can_rx_queue_struct;
static uint8_t can_rx_queue_mem[CAN_RX_QUEUE_LEN * sizeof(can_frame_t)];

/**
 * @brief Initialize software resources and hardware acceptance filters.
 * 
 * Creates the internal RX queue and configures the bxCAN filter banks to 
 * accept all incoming traffic into FIFO 0.
 */
int can_driver_init(void)
{
    /* Create RX Queue using static allocation for reliability */
    can_rx_queue = xQueueCreateStatic(CAN_RX_QUEUE_LEN, sizeof(can_frame_t), 
                                     can_rx_queue_mem, &can_rx_queue_struct);

    /* 
     * Configure global hardware filter to pass-through all messages.
     * Scale: 32-bit (Standard + Extended), Mode: ID Mask (Match nothing = accept everything).
     */
    CAN_FilterTypeDef filter;
    filter.FilterIdHigh = 0x0000;
    filter.FilterIdLow = 0x0000;
    filter.FilterMaskIdHigh = 0x0000;
    filter.FilterMaskIdLow = 0x0000;
    filter.FilterFIFOAssignment = CAN_RX_FIFO0;
    filter.FilterBank = 0;
    filter.FilterMode = CAN_FILTERMODE_IDMASK;
    filter.FilterScale = CAN_FILTERSCALE_32BIT;
    filter.FilterActivation = ENABLE;
    filter.SlaveStartFilterBank = 14;

    if (HAL_CAN_ConfigFilter(&hcan1, &filter) != HAL_OK) {
        return -1;
    }

    return 0;
}

/**
 * @brief Activate CAN notification and start the peripheral.
 */
int can_driver_start(void)
{
    /* Enable RX message pending interrupt */
    if (HAL_CAN_ActivateNotification(&hcan1, CAN_IT_RX_FIFO0_MSG_PENDING) != HAL_OK) {
        return -1;
    }

    /* Start the physical CAN state machine */
    if (HAL_CAN_Start(&hcan1) != HAL_OK) {
        return -1;
    }

    return 0;
}

/**
 * @brief Stop the CAN peripheral and deactivate notifications.
 */
int can_driver_stop(void)
{
    HAL_CAN_DeactivateNotification(&hcan1, CAN_IT_RX_FIFO0_MSG_PENDING);
    return (HAL_CAN_Stop(&hcan1) == HAL_OK) ? 0 : -1;
}

/**
 * @brief Read a buffered frame from the RX queue.
 */
int can_driver_read(can_frame_t *frame)
{
    if (can_rx_queue != NULL && xQueueReceive(can_rx_queue, frame, 0) == pdPASS) {
        return 0;
    }
    return -1;
}

/**
 * @brief HAL ISR Callback: Executed when a message is pending in FIFO 0.
 * 
 * Decodes the HAL message format into the unified can_frame_t and pushes 
 * it to the application-side RX queue.
 */
void HAL_CAN_RxFifo0MsgPendingCallback(CAN_HandleTypeDef *hcan)
{
    if (hcan->Instance == CAN1) {
        CAN_RxHeaderTypeDef rx_header;
        uint8_t rx_data[8];

        /* Retrieve message from hardware FIFO */
        if (HAL_CAN_GetRxMessage(hcan, CAN_RX_FIFO0, &rx_header, rx_data) == HAL_OK) {
            can_frame_t frame;
            
            /* Map HAL header to application-independent frame structure */
            frame.id = (rx_header.IDE == CAN_ID_EXT) ? rx_header.ExtId : rx_header.StdId;
            frame.is_extended = (rx_header.IDE == CAN_ID_EXT);
            frame.is_rtr = (rx_header.RTR == CAN_RTR_REMOTE);
            frame.dlc = rx_header.DLC;
            frame.timestamp = HAL_GetTick();
            
            for (int i = 0; i < 8; i++) {
                frame.data[i] = rx_data[i];
            }

            /* Push to queue; non-blocking to prevent ISR stall */
            if (can_rx_queue != NULL) {
                BaseType_t xHigherPriorityTaskWoken = pdFALSE;
                xQueueSendFromISR(can_rx_queue, &frame, &xHigherPriorityTaskWoken);
                portYIELD_FROM_ISR(xHigherPriorityTaskWoken);
            }
        }
    }
}
