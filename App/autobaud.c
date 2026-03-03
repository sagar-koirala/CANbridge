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
#include "usb_serial.h"
#include "FreeRTOS.h"
#include "task.h"
#include <stdio.h>
#include <string.h>

/* Configuration constants (to be moved to app_config.h in later commits) */
#define AUTOBAUD_TASK_STACK_SIZE 256
#define CAN_SCAN_DWELL_MS         300

/* Static memory and handle ownership */
static TaskHandle_t autobaud_task_handle = NULL;
static StaticTask_t autobaud_task_struct;
static StackType_t autobaud_task_stack[AUTOBAUD_TASK_STACK_SIZE];
static volatile bool autobaud_in_progress = false;

/**
 * @brief Standard bitrate scan order (high probability first)
 */
static const struct {
    can_bitrate_t rate;
    const char *name;
} scan_order[] = {
    {CAN_BITRATE_500K,  "500k"},
    {CAN_BITRATE_250K,  "250k"},
    {CAN_BITRATE_125K,  "125k"},
    {CAN_BITRATE_1000K, "1000k"},
    {CAN_BITRATE_100K,  "100k"},
    {CAN_BITRATE_50K,   "50k"},
    {CAN_BITRATE_20K,   "20k"},
    {CAN_BITRATE_10K,   "10k"},
    {CAN_BITRATE_800K,  "800k"}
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
        BaseType_t xHigherPriorityTaskWoken = pdFALSE;
        vTaskNotifyGiveFromISR(autobaud_task_handle, &xHigherPriorityTaskWoken);
        portYIELD_FROM_ISR(xHigherPriorityTaskWoken);
    }
}

/**
 * @brief Task entry point for autobaud detection
 */
void autobaud_task_entry(void *argument)
{
    (void)argument;
    char log[64];
    autobaud_in_progress = true;
    
    sprintf(log, "\r\n--- Starting Autobaud Scan ---\r\n");
    usb_serial_write((uint8_t*)log, strlen(log));

    for (uint8_t i = 0; i < SCAN_ORDER_COUNT; i++) {
        can_driver_stop();
        
        sprintf(log, "Scanning %s...\r\n", scan_order[i].name);
        usb_serial_write((uint8_t*)log, strlen(log));

        if (can_driver_configure(scan_order[i].rate, CAN_OPMODE_LISTEN_ONLY) != 0) continue;
        
        /* Drain any stale notifications */
        ulTaskNotifyTake(pdTRUE, 0);

        if (can_driver_start() == 0) {
            /* Wait for notification from ISR indicating a frame was received */
            if (ulTaskNotifyTake(pdTRUE, pdMS_TO_TICKS(CAN_SCAN_DWELL_MS)) > 0) {
                /* Valid bitrate detected! */
                sprintf(log, "SUCCESS: Detected bitrate %s\r\n", scan_order[i].name);
                usb_serial_write((uint8_t*)log, strlen(log));
                
                /* Switch to normal mode at detected rate */
                can_driver_stop();
                can_driver_configure(scan_order[i].rate, CAN_OPMODE_NORMAL);
                can_driver_start();

                autobaud_in_progress = false;
                autobaud_task_handle = NULL;
                vTaskDelete(NULL);
            }
        }
    }

    /* Termination: No valid bitrate found */
    can_driver_stop();
    sprintf(log, "FAILURE: No active CAN bus detected.\r\n");
    usb_serial_write((uint8_t*)log, strlen(log));
    
    autobaud_in_progress = false;
    autobaud_task_handle = NULL;
    vTaskDelete(NULL);
}
