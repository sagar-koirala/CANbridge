/**
 * @file autobaud.c
 * @brief CAN bus auto-baud detection task.
 * 
 * Iterates through standard CAN bitrates in Listen-Only mode to detect 
 * the current bus speed without interfering with active traffic.
 * 
 * @author sagar-koirala
 */

#include "autobaud.h"
#include "can_driver.h"
#include "slcan.h"
#include "app_config.h"
#include "FreeRTOS.h"
#include "task.h"
#include "queue.h"

/* Static memory and handle ownership */
static TaskHandle_t autobaud_task_handle = NULL;
static StaticTask_t autobaud_task_struct;
static StackType_t autobaud_task_stack[AUTOBAUD_TASK_STACK_SIZE];
static volatile bool autobaud_in_progress = false;

/**
 * @brief Standard bitrate scan order (high probability first)
 */
static const can_bitrate_t scan_order[] = {
    CAN_BITRATE_500K,
    CAN_BITRATE_250K,
    CAN_BITRATE_125K,
    CAN_BITRATE_1000K,
    CAN_BITRATE_100K,
    CAN_BITRATE_50K,
    CAN_BITRATE_20K,
    CAN_BITRATE_10K,
    CAN_BITRATE_800K
};
#define SCAN_ORDER_COUNT (sizeof(scan_order) / sizeof(scan_order[0]))

void autobaud_start(void)
{
    if (autobaud_task_handle == NULL) {
        autobaud_task_handle = xTaskCreateStatic(autobaud_task_entry, "Autobaud", 
                                                AUTOBAUD_TASK_STACK_SIZE, NULL, 1, 
                                                autobaud_task_stack, &autobaud_task_struct);
    }
}

void autobaud_stop(void)
{
    if (autobaud_task_handle != NULL) {
        vTaskDelete(autobaud_task_handle);
        autobaud_task_handle = NULL;
        autobaud_in_progress = false;
    }
}

bool autobaud_is_running(void)
{
    return autobaud_in_progress;
}

void autobaud_notify_frame(void)
{
    if (autobaud_task_handle != NULL) {
        xTaskNotifyGive(autobaud_task_handle);
    }
}

/**
 * @brief Task entry point for autobaud detection
 */
void autobaud_task_entry(void *argument)
{
    (void)argument;
    autobaud_in_progress = true;
    QueueHandle_t driver_queue = can_driver_get_rx_queue();

    for (uint8_t i = 0; i < SCAN_ORDER_COUNT; i++) {
        can_driver_stop();

        if (can_driver_configure(scan_order[i], CAN_OPMODE_LISTEN_ONLY) != 0) continue;
        
        /* Flush driver queue and drain stale notifications */
        xQueueReset(driver_queue);
        ulTaskNotifyTake(pdTRUE, 0);

        if (can_driver_start() == 0) {
            /* Wait for notification from can_rx_task indicating a frame was received */
            if (ulTaskNotifyTake(pdTRUE, pdMS_TO_TICKS(CAN_SCAN_DWELL_MS)) > 0) {
                /* Switch to normal mode at detected rate */
                can_driver_stop();
                can_driver_configure(scan_order[i], CAN_OPMODE_NORMAL);
                can_driver_start();

                /* Sync SLCAN state */
                slcan_set_bitrate(scan_order[i]);
                slcan_set_state(SLCAN_STATE_OPEN);

                autobaud_in_progress = false;
                autobaud_task_handle = NULL;
                vTaskDelete(NULL);
            }
        }
    }

    /* Termination: No valid bitrate found */
    can_driver_stop();
    
    autobaud_in_progress = false;
    autobaud_task_handle = NULL;
    vTaskDelete(NULL);
}
