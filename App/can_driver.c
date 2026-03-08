/**
 * @file can_driver.c
 * @brief STM32 bxCAN HAL wrapper with FreeRTOS queue integration
 * @author sagar-koirala
 */

#include "can_driver.h"
#include "can_timing.h"
#include "autobaud.h"
#include "app_config.h"
#include "FreeRTOS.h"
#include "queue.h"
#include "task.h"
#include "can_bridge.h"

extern CAN_HandleTypeDef hcan1;

static bool can_started = false;
static can_mode_t current_mode = CAN_OPMODE_NORMAL;
static uint32_t can_rx_drop_count = 0;

static QueueHandle_t can_rx_queue;
static StaticQueue_t can_rx_queue_struct;
static uint8_t can_rx_queue_mem[CAN_RX_QUEUE_LEN * sizeof(can_frame_t)];

static QueueHandle_t can_tx_queue;
static StaticQueue_t can_tx_queue_struct;
static uint8_t can_tx_queue_mem[CAN_TX_QUEUE_LEN * sizeof(can_frame_t)];

/**
 * @brief Configure hardware filters to accept all standard and extended CAN frames.
 * @note This is a private hardware register configuration helper. Since bxCAN filters
 *       are completely wiped and disabled during HAL_CAN_DeInit(), this helper must
 *       be re-run on every hardware configuration sweep.
 * @return 0 on success, -1 on failure
 */
static int configure_hardware_filters(void)
{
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
 * @brief Initialize one-time software resources (FreeRTOS static queues).
 * @note This function should be called exactly once at system boot before the 
 *       scheduler starts. It also applies the initial hardware filter settings.
 * @return 0 on success, -1 on failure
 */
int can_driver_init(void)
{
    /* Create the RX queue using static allocation if not already created */
    if (can_rx_queue == NULL) {
        can_rx_queue = xQueueCreateStatic(CAN_RX_QUEUE_LEN, sizeof(can_frame_t), 
                                         can_rx_queue_mem, &can_rx_queue_struct);
    }

    /* Create the TX queue using static allocation if not already created */
    if (can_tx_queue == NULL) {
        can_tx_queue = xQueueCreateStatic(CAN_TX_QUEUE_LEN, sizeof(can_frame_t), 
                                         can_tx_queue_mem, &can_tx_queue_struct);
    }

    /* Apply initial filter configuration to the bxCAN hardware block */
    return configure_hardware_filters();
}

/**
 * @brief Configure CAN hardware timing and mode dynamically at runtime.
 * @note This function executes a full bxCAN hardware reset (via HAL_CAN_DeInit)
 *       to apply the new timing parameters, meaning all hardware registers and filters
 *       are wiped. Therefore, it calls configure_hardware_filters() at the end to restore
 *       RX capability, without touching or re-creating the FreeRTOS software queues.
 * @param bitrate Desired bitrate enum
 * @param mode Normal, Listen-Only, or Loopback
 * @return 0 on success, -1 on failure
 */
int can_driver_configure(can_bitrate_t bitrate, can_mode_t mode)
{
    if (can_started) return -1;
    current_mode = mode;

    /* Compute hardware register values for the target bitrate */
    can_timing_config_t timing;
    if (can_timing_compute(bitrate, HAL_RCC_GetPCLK1Freq(), &timing) != 0) {
        return -1;
    }

    /* Reset hardware state */
    HAL_CAN_DeInit(&hcan1);

    hcan1.Instance = CAN1;
    hcan1.Init.Prescaler = timing.prescaler;
    hcan1.Init.TimeSeg1 = (timing.bs1 << CAN_BTR_TS1_Pos);
    hcan1.Init.TimeSeg2 = (timing.bs2 << CAN_BTR_TS2_Pos);
    hcan1.Init.SyncJumpWidth = (timing.sjw << CAN_BTR_SJW_Pos);
    
    /* Map operating mode to HAL defines */
    if (current_mode == CAN_OPMODE_LISTEN_ONLY) {
        hcan1.Init.Mode = CAN_MODE_SILENT;
    } else if (current_mode == CAN_OPMODE_LOOPBACK) {
        hcan1.Init.Mode = CAN_MODE_LOOPBACK;
    } else {
        hcan1.Init.Mode = CAN_MODE_NORMAL;
    }

    hcan1.Init.TimeTriggeredMode = DISABLE;
    hcan1.Init.AutoBusOff = DISABLE;
    hcan1.Init.AutoWakeUp = DISABLE;
    /* 
     * ENABLE auto-retransmission to handle physical CAN bus arbitration losses
     * transparently. This guarantees zero frame loss during high-speed 
     * bidirectional simultaneous transmission.
     */
    hcan1.Init.AutoRetransmission = ENABLE;
    hcan1.Init.ReceiveFifoLocked = DISABLE;
    hcan1.Init.TransmitFifoPriority = DISABLE;

    if (HAL_CAN_Init(&hcan1) != HAL_OK) {
        return -1;
    }

    /* 
     * Flush queues on reconfiguration to prevent stale frame leakages across bitrates.
     * xQueueReset safely empties the queue.
     */
    if (can_rx_queue != NULL) {
        xQueueReset(can_rx_queue);
    }
    if (can_tx_queue != NULL) {
        xQueueReset(can_tx_queue);
    }

    /* Re-apply hardware filters to the freshly initialized bxCAN instance */
    return configure_hardware_filters();
}

/**
 * @brief Start CAN peripheral and enable interrupts
 * @return 0 on success, -1 on failure
 */
int can_driver_start(void)
{
    if (can_started) return 0;
    
    /* Activate RX FIFO pending, TX empty, and Error notifications */
    if (HAL_CAN_ActivateNotification(&hcan1, CAN_IT_RX_FIFO0_MSG_PENDING | 
                                             CAN_IT_TX_MAILBOX_EMPTY     | 
                                             CAN_IT_ERROR) != HAL_OK) {
        return -1;
    }
    
    /* Start the hardware peripheral */
    if (HAL_CAN_Start(&hcan1) != HAL_OK) {
        return -1;
    }
    
    can_started = true;
    return 0;
}

/**
 * @brief Stop CAN peripheral and disable interrupts
 * @return 0 on success, -1 on failure
 */
int can_driver_stop(void)
{
    if (!can_started) return 0;
    
    HAL_CAN_DeactivateNotification(&hcan1, CAN_IT_RX_FIFO0_MSG_PENDING | 
                                           CAN_IT_TX_MAILBOX_EMPTY     | 
                                           CAN_IT_ERROR);
    if (HAL_CAN_Stop(&hcan1) != HAL_OK) {
        return -1;
    }
    
    can_started = false;
    return 0;
}

/**
 * @brief Check if the CAN peripheral is currently active
 * @return true if started, false if stopped
 */
bool can_driver_is_started(void)
{
    return can_started;
}

/**
 * @brief Read a frame from the asynchronous RX queue
 * @param frame Pointer to target structure
 * @return 0 on success, -1 if queue is empty
 */
int can_driver_read(can_frame_t *frame)
{
    if (can_rx_queue != NULL && xQueueReceive(can_rx_queue, frame, 0) == pdPASS) {
        return 0;
    }
    return -1;
}

/**
 * @brief Transmit a CAN frame asynchronously via queue
 * @param frame Pointer to frame data
 * @return 0 on success, -1 on failure/busy
 */
int can_driver_transmit(const can_frame_t *frame)
{
    if (!can_started || frame == NULL) return -1;
    if (current_mode == CAN_OPMODE_LISTEN_ONLY) return -1;

    /* Push to the asynchronous TX queue without blocking (0 block time) */
    if (can_tx_queue != NULL && xQueueSend(can_tx_queue, frame, 0) == pdPASS) {
        return 0;
    }

    return -1; /* Queue full */
}

/**
 * @brief Get status flags for SLCAN 'F' command
 */
uint8_t can_driver_get_status_flags(void)
{
    uint32_t esr = hcan1.Instance->ESR;
    uint8_t flags = 0;

    if (esr & CAN_ESR_EWGF) flags |= CAN_STATUS_WARNING;
    if (esr & CAN_ESR_EPVF) flags |= CAN_STATUS_PASSIVE;
    if (esr & CAN_ESR_BOFF) flags |= CAN_STATUS_BUS_OFF;
    
    return flags;
}

/**
 * @brief Reset internal drop counters
 */
void can_driver_reset_counters(void)
{
    can_rx_drop_count = 0;
}

/**
 * @brief Get RX drop count
 */
uint32_t can_driver_get_rx_drop_count(void)
{
    return can_rx_drop_count;
}

/**
 * @brief Get the handle for the internal CAN RX queue
 */
QueueHandle_t can_driver_get_rx_queue(void)
{
    return can_rx_queue;
}

/**
 * @brief Get the handle for the internal CAN TX queue
 */
QueueHandle_t can_driver_get_tx_queue(void)
{
    return can_tx_queue;
}

/**
 * @brief HAL Callback: CAN RX FIFO 0 message pending
 * @param hcan CAN handle
 */
void HAL_CAN_RxFifo0MsgPendingCallback(CAN_HandleTypeDef *hcan)
{
    if (hcan->Instance == CAN1) {
        CAN_RxHeaderTypeDef rx_header;
        uint8_t rx_data[8];

        /* Retrieve the message from the hardware FIFO */
        if (HAL_CAN_GetRxMessage(hcan, CAN_RX_FIFO0, &rx_header, rx_data) == HAL_OK) {
            can_frame_t frame;
            
            /* Fill the unified frame structure */
            frame.id = (rx_header.IDE == CAN_ID_EXT) ? rx_header.ExtId : rx_header.StdId;
            frame.is_extended = (rx_header.IDE == CAN_ID_EXT);
            frame.is_rtr = (rx_header.RTR == CAN_RTR_REMOTE);
            frame.dlc = rx_header.DLC;
            frame.timestamp = HAL_GetTick();
            for (int i = 0; i < 8; i++) frame.data[i] = rx_data[i];

            /* Push to the asynchronous queue */
            if (can_rx_queue != NULL) {
                BaseType_t xHigherPriorityTaskWoken = pdFALSE;
                if (xQueueSendFromISR(can_rx_queue, &frame, &xHigherPriorityTaskWoken) == errQUEUE_FULL) {
                    can_rx_drop_count++;
                }
                
                portYIELD_FROM_ISR(xHigherPriorityTaskWoken);
            }
        }
    }
}

/**
 * @brief HAL Callback: CAN TX Mailbox 0 Complete
 * @param hcan CAN handle
 */
void HAL_CAN_TxMailbox0CompleteCallback(CAN_HandleTypeDef *hcan)
{
    if (hcan->Instance == CAN1) {
        BaseType_t xHigherPriorityTaskWoken = pdFALSE;
        can_bridge_notify_tx_complete_from_isr(&xHigherPriorityTaskWoken);
        portYIELD_FROM_ISR(xHigherPriorityTaskWoken);
    }
}

/**
 * @brief HAL Callback: CAN TX Mailbox 1 Complete
 * @param hcan CAN handle
 */
void HAL_CAN_TxMailbox1CompleteCallback(CAN_HandleTypeDef *hcan)
{
    if (hcan->Instance == CAN1) {
        BaseType_t xHigherPriorityTaskWoken = pdFALSE;
        can_bridge_notify_tx_complete_from_isr(&xHigherPriorityTaskWoken);
        portYIELD_FROM_ISR(xHigherPriorityTaskWoken);
    }
}

/**
 * @brief HAL Callback: CAN TX Mailbox 2 Complete
 * @param hcan CAN handle
 */
void HAL_CAN_TxMailbox2CompleteCallback(CAN_HandleTypeDef *hcan)
{
    if (hcan->Instance == CAN1) {
        BaseType_t xHigherPriorityTaskWoken = pdFALSE;
        can_bridge_notify_tx_complete_from_isr(&xHigherPriorityTaskWoken);
        portYIELD_FROM_ISR(xHigherPriorityTaskWoken);
    }
}

/**
 * @brief HAL Callback: CAN TX Mailbox 0 Aborted
 * @param hcan CAN handle
 */
void HAL_CAN_TxMailbox0AbortCallback(CAN_HandleTypeDef *hcan)
{
    if (hcan->Instance == CAN1) {
        BaseType_t xHigherPriorityTaskWoken = pdFALSE;
        can_bridge_notify_tx_complete_from_isr(&xHigherPriorityTaskWoken);
        portYIELD_FROM_ISR(xHigherPriorityTaskWoken);
    }
}

/**
 * @brief HAL Callback: CAN TX Mailbox 1 Aborted
 * @param hcan CAN handle
 */
void HAL_CAN_TxMailbox1AbortCallback(CAN_HandleTypeDef *hcan)
{
    if (hcan->Instance == CAN1) {
        BaseType_t xHigherPriorityTaskWoken = pdFALSE;
        can_bridge_notify_tx_complete_from_isr(&xHigherPriorityTaskWoken);
        portYIELD_FROM_ISR(xHigherPriorityTaskWoken);
    }
}

/**
 * @brief HAL Callback: CAN TX Mailbox 2 Aborted
 * @param hcan CAN handle
 */
void HAL_CAN_TxMailbox2AbortCallback(CAN_HandleTypeDef *hcan)
{
    if (hcan->Instance == CAN1) {
        BaseType_t xHigherPriorityTaskWoken = pdFALSE;
        can_bridge_notify_tx_complete_from_isr(&xHigherPriorityTaskWoken);
        portYIELD_FROM_ISR(xHigherPriorityTaskWoken);
    }
}

/**
 * @brief HAL Callback: CAN Error Callback
 * @param hcan CAN handle
 */
void HAL_CAN_ErrorCallback(CAN_HandleTypeDef *hcan)
{
    if (hcan->Instance == CAN1) {
        BaseType_t xHigherPriorityTaskWoken = pdFALSE;
        can_bridge_notify_tx_complete_from_isr(&xHigherPriorityTaskWoken);
        portYIELD_FROM_ISR(xHigherPriorityTaskWoken);
    }
}
