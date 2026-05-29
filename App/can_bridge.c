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
#include "status_led.h"
#include "modem.h"
#include "app_config.h"
#include "app_cmd.h"
#include "FreeRTOS.h"
#include "task.h"
#include "queue.h"
#include "main.h"
#include <string.h>

/* Global persistent configuration store */
static nvs_config_t global_config;

const nvs_config_t* can_bridge_get_config(void)
{
    return &global_config;
}

nvs_config_t* can_bridge_get_mutable_config(void)
{
    return &global_config;
}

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

#if BOARD_HAS_MODEM
/* Modem Task and Queue (Static Allocation) */
static QueueHandle_t net_tx_queue;
static StaticQueue_t net_tx_queue_struct;
static uint8_t net_tx_queue_mem[NET_TX_QUEUE_LEN * sizeof(can_frame_t)];

static TaskHandle_t modem_task_handle;
static StaticTask_t modem_task_struct;
static StackType_t modem_task_stack[MODEM_TASK_STACK_SIZE];
#endif

extern CAN_HandleTypeDef hcan1;

/* --- Hook Implementations --- */

static void pre_open_hook(void)
{
    /* Stop any active driver before the protocol opens the driver */
    can_driver_stop();

    /* Clear any stale boot-time errors or blinking on manual open */
    status_led_set(1, LED_OFF);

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
            /* Toggle the activity LED on each received frame */
            status_led_set(1, LED_TOGGLE_ONCE);

            /* Forward to SLCAN task if protocol is open */
            if (slcan_get_state() == SLCAN_STATE_OPEN) {
                if (xQueueSend(slcan_tx_queue, &frame, 0) == pdPASS) {
                    /* Wake up SLCAN task for immediate processing */
                    xTaskNotifyGive(slcan_task_handle);
                }
            }
            
            #if BOARD_HAS_MODEM
                        /* Forward to modem queue */
                        if (net_tx_queue != NULL) {
                            xQueueSend(net_tx_queue, &frame, 0);
                        }
            #endif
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
            status_led_set(1, LED_TOGGLE_ONCE);
        }
    }
}

static can_bitrate_t execute_autobaud_scan(void)
{
    /* Suspend the RX task so we can control driver queue exclusively */
    if (can_rx_task_handle != NULL) {
        vTaskSuspend(can_rx_task_handle);
    }

    /* Fast blink indicates search in progress */
    status_led_set(1, LED_BLINK_FAST);

    can_bitrate_t detected = autobaud_perform_scan();

    status_led_set(1, LED_OFF); /* Turn off search pattern (success or failure returns to idle) */

    /* Resume the RX task. 
     * NOTE: In the automatic boot-scan path, can_rx_task will resume and 
     * immediately block on xQueueReceive(driver_queue, ..., portMAX_DELAY) 
     * since the CAN driver hasn't been configured and started in NORMAL mode yet. 
     * This is intentional and perfectly safe; can_rx_task will block harmlessly 
     * and wake up the instant the driver is restarted and active frames arrive. */
    if (can_rx_task_handle != NULL) {
        vTaskResume(can_rx_task_handle);
    }

    return detected;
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

    /* Allow the FreeRTOS scheduler to fully settle and all tasks to reach 
     * their respective blocking points before initiating boot-time setup. */
    vTaskDelay(pdMS_TO_TICKS(10));

    if (global_config.can_scan_enabled) {
        /* Boot-time auto-scan and auto-open */
        can_bitrate_t detected = execute_autobaud_scan();
        if (detected != CAN_BITRATE_UNKNOWN) {
            if (can_driver_configure(detected, CAN_OPMODE_NORMAL) == 0 &&
                can_driver_start() == 0) {
                slcan_set_state(SLCAN_STATE_OPEN);
                status_led_set(1, LED_ON); /* Solid ON when open */
            }
        }

        /* Discard any bytes that arrived in the USB RX ring buffer during the scan. */
        { uint8_t discard; while (usb_serial_read(&discard) == 0) {} }
    } else {
        /* If auto-scan is disabled, boot in standard closed SLCAN state with LED off */
        slcan_set_state(SLCAN_STATE_CLOSED);
        status_led_set(1, LED_OFF);
    }

    while (1) {
        /* 1. Process all available bytes from USB serial */
        while (usb_serial_read(&c) == 0) {
            if (!app_cmd_process_byte(c)) {
                slcan_process_byte(c);
            }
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

static void usb_rx_notify_handler(void *pxHigherPriorityTaskWoken)
{
    if (slcan_task_handle != NULL) {
        vTaskNotifyGiveFromISR(slcan_task_handle, (BaseType_t *)pxHigherPriorityTaskWoken);
    }
}

void can_bridge_init(void)
{
    /* Load configuration from Non-Volatile Storage (NVS) */
    nvs_load_config(&global_config);

    /* 1. Initialize drivers and SLCAN logic */
    can_driver_init();
    usb_serial_init();
    usb_serial_set_rx_notify_callback(usb_rx_notify_handler);
    
    /* Initialize status LEDs and create background task */
    status_led_init();
    status_led_create_task();
    
    slcan_init(usb_serial_write);
    slcan_set_pre_open_callback(pre_open_hook);
    slcan_set_autobaud_callback(execute_autobaud_scan);
    slcan_set_bitrate((can_bitrate_t)global_config.can_bitrate);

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

#if BOARD_HAS_MODEM
    extern UART_HandleTypeDef huart4;

    /* Create modem queue and task */
    net_tx_queue = xQueueCreateStatic(NET_TX_QUEUE_LEN, sizeof(can_frame_t), 
                                      net_tx_queue_mem, &net_tx_queue_struct);

    static modem_hw_config_t modem_config;
    modem_config.huart = &huart4;
    modem_config.stat_port = GSM_STAT_GPIO_Port;
    modem_config.stat_pin = GSM_STAT_Pin;
    modem_config.pwrkey_port = GSM_PWRKEY_GPIO_Port;
    modem_config.pwrkey_pin = GSM_PWRKEY_Pin;
    modem_config.reset_port = GSM_RESET_GPIO_Port;
    modem_config.reset_pin = GSM_RESET_Pin;
    modem_config.fm_port = GSM_FM_GPIO_Port;
    modem_config.fm_pin = GSM_FM_Pin;
    modem_config.tx_queue = net_tx_queue;
    modem_config.nvs_cfg = &global_config;

    modem_init(&modem_config);

    modem_task_handle = xTaskCreateStatic(modem_task_entry, "MODEM", MODEM_TASK_STACK_SIZE, 
                                          NULL, 2, modem_task_stack, &modem_task_struct);
#endif
}

void can_bridge_notify_tx_complete_from_isr(BaseType_t *pxHigherPriorityTaskWoken)
{
    if (can_tx_task_handle != NULL) {
        vTaskNotifyGiveFromISR(can_tx_task_handle, pxHigherPriorityTaskWoken);
    }
}
