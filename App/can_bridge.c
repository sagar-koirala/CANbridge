/**
 * @file can_bridge.c
 * @brief Main FreeRTOS task orchestration for CANbridge
 * @author sagar-koirala
 */

#include "can_bridge.h"
#include "can_driver.h"
#include "slcan.h"
#include "usb_serial.h"
#include "autobaud.h"
#include "app_config.h"
#include "FreeRTOS.h"
#include "task.h"
#include "queue.h"
#include "main.h"
#include <string.h>

/* Queues (Static Allocation) */
static QueueHandle_t slcan_tx_queue;
static StaticQueue_t slcan_tx_queue_struct;
static uint8_t slcan_tx_queue_mem[SLCAN_TX_QUEUE_LEN * sizeof(can_frame_t)];

/* Tasks (Static Allocation) */
static TaskHandle_t can_rx_task_handle;
static StaticTask_t can_rx_task_struct;
static StackType_t can_rx_task_stack[CAN_RX_TASK_STACK_SIZE];

static TaskHandle_t can_tx_task_handle;
static StaticTask_t can_tx_task_struct;
static StackType_t can_tx_task_stack[CAN_TX_TASK_STACK_SIZE];

static TaskHandle_t slcan_task_handle;
static StaticTask_t slcan_task_struct;
static StackType_t slcan_task_stack[SLCAN_TASK_STACK_SIZE];

extern CAN_HandleTypeDef hcan1;

/* --- Hook Implementations --- */

static void pre_open_hook(void)
{
    /* Stop any active scanning before the protocol opens the driver */
    autobaud_stop();
    can_driver_stop();

    /* Flush the SLCAN TX queue to clear any stale frames before re-opening */
    if (slcan_tx_queue != NULL) {
        xQueueReset(slcan_tx_queue);
    }
}

/* --- Task Implementations --- */

/**
 * @brief Task 1 — can_rx_task: Dispatches frames from the driver to protocol tasks
 */
static void can_rx_task(void *argument)
{
    (void)argument;
    can_frame_t frame;
    QueueHandle_t driver_queue = can_driver_get_rx_queue();

    while (1) {
        if (xQueueReceive(driver_queue, &frame, portMAX_DELAY) == pdPASS) {
            /* If autobaud is running, notify it and skip forwarding */
            if (autobaud_is_running()) {
                autobaud_notify_frame();
                continue;
            }

            /* Forward to SLCAN task if protocol is open */
            if (slcan_get_state() == SLCAN_STATE_OPEN) {
                if (xQueueSend(slcan_tx_queue, &frame, 0) == pdPASS) {
                    /* Wake up SLCAN task for immediate processing */
                    xTaskNotifyGive(slcan_task_handle);
                }
            }
        }
    }
}

/**
 * @brief Task 2 — can_tx_task: Feeds bxCAN hardware mailboxes from the TX software queue
 */
static void can_tx_task(void *argument)
{
    (void)argument;
    can_frame_t frame;
    QueueHandle_t tx_queue = can_driver_get_tx_queue();

    while (1) {
        /* Wait for a frame to transmit from the queue */
        if (xQueueReceive(tx_queue, &frame, portMAX_DELAY) == pdPASS) {
            /* 
             * Wait until a bxCAN hardware mailbox becomes free.
             * If all three hardware mailboxes are currently full, the task blocks
             * efficiently on a FreeRTOS task notification. When any transmission
             * completes, aborts, or errors, the CAN TX/SCE ISR triggers the HAL 
             * callbacks, which notify this task to resume and check the free level again.
             */
            while (HAL_CAN_GetTxMailboxesFreeLevel(&hcan1) == 0) {
                ulTaskNotifyTake(pdTRUE, portMAX_DELAY);
            }

            /* Prepare TX header */
            CAN_TxHeaderTypeDef tx_header;
            uint32_t tx_mailbox;
            
            if (frame.is_extended) {
                tx_header.IDE = CAN_ID_EXT;
                tx_header.ExtId = frame.id;
            } else {
                tx_header.IDE = CAN_ID_STD;
                tx_header.StdId = frame.id;
            }
            
            tx_header.RTR = frame.is_rtr ? CAN_RTR_REMOTE : CAN_RTR_DATA;
            tx_header.DLC = frame.dlc;
            tx_header.TransmitGlobalTime = DISABLE;

            /* Add message to the hardware mailbox */
            HAL_CAN_AddTxMessage(&hcan1, &tx_header, frame.data, &tx_mailbox);
        }
    }
}

/**
 * @brief Task 3 — slcan_task: Handles USB serial I/O and SLCAN protocol
 */
static void slcan_task(void *argument)
{
    (void)argument;
    uint8_t c;
    can_frame_t frame;
    char slcan_buf[32];

    while (1) {
        /* 1. Process all available bytes from USB serial */
        while (usb_serial_read(&c) == 0) {
            slcan_process_byte(c);
        }

        /* 2. Process all CAN frames pending for SLCAN encoding */
        while (xQueueReceive(slcan_tx_queue, &frame, 0) == pdPASS) {
            int len = slcan_encode_frame(&frame, slcan_buf, sizeof(slcan_buf));
            if (len > 0) {
                usb_serial_write((uint8_t*)slcan_buf, len);
            }
        }

        /* Wait for notification from can_rx_task or a periodic timeout */
        ulTaskNotifyTake(pdTRUE, pdMS_TO_TICKS(10));
    }
}

void can_bridge_init(void)
{
    /* 1. Initialize drivers and SLCAN logic */
    can_driver_init();
    usb_serial_init();
    
    slcan_init((slcan_write_fn_t)usb_serial_write);
    slcan_set_pre_open_callback(pre_open_hook);

    /* 2. Create internal queues */
    slcan_tx_queue = xQueueCreateStatic(SLCAN_TX_QUEUE_LEN, sizeof(can_frame_t), 
                                       slcan_tx_queue_mem, &slcan_tx_queue_struct);

    /* 3. Create application tasks */
    can_rx_task_handle = xTaskCreateStatic(can_rx_task, "CAN_RX", CAN_RX_TASK_STACK_SIZE, 
                                          NULL, 4, can_rx_task_stack, &can_rx_task_struct);
    
    can_tx_task_handle = xTaskCreateStatic(can_tx_task, "CAN_TX", CAN_TX_TASK_STACK_SIZE, 
                                          NULL, 4, can_tx_task_stack, &can_tx_task_struct);
    
    slcan_task_handle = xTaskCreateStatic(slcan_task, "SLCAN", SLCAN_TASK_STACK_SIZE, 
                                         NULL, 3, slcan_task_stack, &slcan_task_struct);

    /* 4. Start automatic bitrate detection if enabled */
#if CAN_SCAN_ENABLED
    autobaud_start();
#endif
}

void can_bridge_notify_tx_complete_from_isr(BaseType_t *pxHigherPriorityTaskWoken)
{
    if (can_tx_task_handle != NULL) {
        vTaskNotifyGiveFromISR(can_tx_task_handle, pxHigherPriorityTaskWoken);
    }
}
