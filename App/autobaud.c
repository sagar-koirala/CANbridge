/**
 * @file autobaud.c
 * @brief CAN bus auto-baud detection utility.
 * 
 * Sweeps through standard CAN bitrates in Listen-Only mode to detect 
 * the current bus speed without interfering with active traffic.
 * 
 * @author sagar-koirala
 */

#include "autobaud.h"
#include "can_driver.h"
#include "app_config.h"
#include "FreeRTOS.h"
#include "queue.h"
#include "task.h"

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

can_bitrate_t autobaud_perform_scan(void)
{
    QueueHandle_t driver_queue = can_driver_get_rx_queue();
    can_frame_t dummy_frame;

    for (uint8_t i = 0; i < SCAN_ORDER_COUNT; i++) {
        can_driver_stop();

        if (can_driver_configure(scan_order[i], CAN_OPMODE_LISTEN_ONLY) != 0) {
            continue;
        }
        
        /* Flush queue to discard any stale frames from previous attempts */
        xQueueReset(driver_queue);

        if (can_driver_start() == 0) {
            /* Wait for a frame to arrive on the queue during the dwell time */
            if (xQueueReceive(driver_queue, &dummy_frame, pdMS_TO_TICKS(CAN_SCAN_DWELL_MS)) == pdPASS) {
                /* Bitrate detected successfully! */
                can_driver_stop();
                return scan_order[i];
            }
        }
    }

    /* Clean up if no valid bitrate was found */
    can_driver_stop();
    return CAN_BITRATE_UNKNOWN;
}
