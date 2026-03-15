/**
 * @file modem.c
 * @brief Professional SIM7600 modem driver - FreeRTOS optimized
 * 
 * Owns the state machine for cellular network registration and UDP tunnel 
 * management. Replicates validated legacy timing and hardware logic.
 * @author sagar-koirala
 */

#include "modem.h"

#if BOARD_HAS_MODEM

#include "app_config.h"
#include "FreeRTOS.h"
#include "task.h"
#include "queue.h"
#include "main.h"
#include "status_led.h"
#include "can_driver.h"
#include "panda_encode.h"
#include "usb_serial.h"
#include <string.h>
#include <stdio.h>

/* Dependency Check */
extern QueueHandle_t net_tx_queue;
extern UART_HandleTypeDef huart4;

/* --- Private Definitions --- */

/* 
 * The following buffers and indices are declared at file scope (static) 
 * rather than local to the task to conserve stack space. Placing these 
 * on the stack would risk overflow during complex HAL or snprintf calls.
 */

/* RX: DMA Circular Buffer for hardware interaction */
#define MODEM_DMA_RX_BUF_SIZE 256
static uint8_t modem_dma_rx_buf[MODEM_DMA_RX_BUF_SIZE];
static uint16_t last_dma_pos = 0;

/* RX: Persistent Response Accumulator for logical parsing */
#define AT_RSP_BUF_SIZE 1024
static char at_rsp_buf[AT_RSP_BUF_SIZE];
static uint16_t at_rsp_idx = 0;

/* System Status Tracking */
static char modem_state[16] = "INIT";

/* --- Diagnostic API --- */

/**
 * @brief Provide real-time diagnostic status
 * @param buf Output buffer
 * @param bufsize Buffer capacity
 * @return Number of bytes written
 */
int modem_get_diag(char *buf, size_t bufsize)
{
    uint8_t stat = (uint8_t)HAL_GPIO_ReadPin(GSM_STAT_GPIO_Port, GSM_STAT_Pin);
    return snprintf(buf, bufsize, "STATE=%s,RSP_LEN=%d,STAT=%d,ERR=%02lX", 
                    modem_state, (int)at_rsp_idx, (int)stat, huart4.ErrorCode);
}

/* --- Internal Helpers --- */

/**
 * @brief (Re)initialize UART and DMA for specified baud rate
 */
static void modem_uart_dma_reinit(uint32_t baud)
{
    HAL_UART_Abort(&huart4);
    HAL_UART_DeInit(&huart4);
    
    huart4.Init.BaudRate = baud;
    huart4.Init.WordLength = UART_WORDLENGTH_8B;
    huart4.Init.StopBits = UART_STOPBITS_1;
    huart4.Init.Parity = UART_PARITY_NONE;
    huart4.Init.Mode = UART_MODE_TX_RX;
    huart4.Init.HwFlowCtl = UART_HWCONTROL_NONE;
    huart4.Init.OverSampling = UART_OVERSAMPLING_16;
    huart4.Init.OneBitSampling = UART_ONE_BIT_SAMPLE_DISABLE;
    huart4.AdvancedInit.AdvFeatureInit = UART_ADVFEATURE_NO_INIT;
    
    HAL_UART_Init(&huart4);

    /* Explicitly clear any stale error flags (FE, NE, ORE) from the ISR register */
    __HAL_UART_CLEAR_FLAG(&huart4, UART_CLEAR_FEF | UART_CLEAR_NEF | UART_CLEAR_OREF);
    
    last_dma_pos = 0;
    at_rsp_idx = 0;
    at_rsp_buf[0] = '\0';
    
    HAL_UART_Receive_DMA(&huart4, modem_dma_rx_buf, MODEM_DMA_RX_BUF_SIZE);
}

/**
 * @brief Clear the logical response accumulator
 */
static void modem_clear_rsp(void)
{
    at_rsp_idx = 0;
    at_rsp_buf[0] = '\0';
}

/**
 * @brief Check if target string exists in the current response buffer.
 * Automatically recovers from UART hardware errors.
 */
static bool modem_check(const char *expected)
{
    /* Hardware Health Guard: recovers from framing/noise errors common during
       modem cold boot at AT command baud rate (115200). */
    if (huart4.ErrorCode != HAL_UART_ERROR_NONE || 
        huart4.hdmarx == NULL || 
        huart4.hdmarx->State != HAL_DMA_STATE_BUSY) {
        modem_uart_dma_reinit(huart4.Init.BaudRate);
        return false;
    }

    /* Update Accumulator from DMA */
    uint16_t current_pos = MODEM_DMA_RX_BUF_SIZE - (uint16_t)__HAL_DMA_GET_COUNTER(huart4.hdmarx);
    
    while (last_dma_pos != current_pos) {
        uint8_t c = modem_dma_rx_buf[last_dma_pos];
        last_dma_pos = (last_dma_pos + 1) % MODEM_DMA_RX_BUF_SIZE;
        
        if (at_rsp_idx < (AT_RSP_BUF_SIZE - 1)) {
            at_rsp_buf[at_rsp_idx++] = (char)c;
            at_rsp_buf[at_rsp_idx] = '\0';
        } else {
            /* Slide window: Keep last 512 bytes to prevent string splitting */
            memmove(at_rsp_buf, at_rsp_buf + 512, 512);
            at_rsp_idx = 512;
            at_rsp_buf[at_rsp_idx++] = (char)c;
            at_rsp_buf[at_rsp_idx] = '\0';
        }
    }
    
    return (strstr(at_rsp_buf, expected) != NULL);
}

/**
 * @brief Non-blocking wait for a specific response string
 */
static bool modem_wait(const char *expected, uint32_t timeout_ms)
{
    uint32_t start = xTaskGetTickCount();
    while ((xTaskGetTickCount() - start) < pdMS_TO_TICKS(timeout_ms)) {
        if (modem_check(expected)) return true;
        vTaskDelay(pdMS_TO_TICKS(50));
    }
    return false;
}

/**
 * @brief Send an AT command and clear response buffer
 */
static void modem_send(const char *cmd)
{
    modem_clear_rsp();
    HAL_UART_Transmit(&huart4, (uint8_t*)cmd, (uint16_t)strlen(cmd), 1000);
}

/**
 * @brief Connection Sequence (Validated Legacy Steps)
 * Steps 5–8: Connection, Network, Baud Switch, Tunnel
 * @return true if CONNECTED, false on error
 */
static bool modem_connect(void)
{
    char cmd[128];

    strncpy(modem_state, "ATE0", sizeof(modem_state));
    modem_send("ATE0\r\n"); modem_wait("OK", 1000);

    strncpy(modem_state, "CLOSENET", sizeof(modem_state));
    modem_send("AT+NETCLOSE\r\n"); modem_wait("OK", 2000);

    strncpy(modem_state, "APN", sizeof(modem_state));
    snprintf(cmd, sizeof(cmd), "AT+CGDCONT=1,\"IP\",\"%s\"\r\n", DEFAULT_MODEM_APN);
    modem_send(cmd); modem_wait("OK", 1000);

    strncpy(modem_state, "CIPMODE", sizeof(modem_state));
    modem_send("AT+CIPMODE=1\r\n"); modem_wait("OK", 1000);

    /* 6. Network Registration */
    strncpy(modem_state, "NETOPEN", sizeof(modem_state));
    modem_send("AT+NETOPEN\r\n");
    if (!modem_wait("+NETOPEN: 0", 15000)) {
        modem_send("AT+NETOPEN?\r\n");
        if (!modem_wait("+NETOPEN: 1", 2000)) {
            return false;
        }
    }

    /* 7. Baud rate switch for high-speed data mode */
    strncpy(modem_state, "SETBAUD", sizeof(modem_state));
    snprintf(cmd, sizeof(cmd), "AT+IPR=%d\r\n", MODEM_DATA_BAUDRATE);
    modem_send(cmd); modem_wait("OK", 1000);
    
    modem_uart_dma_reinit(MODEM_DATA_BAUDRATE);
    vTaskDelay(pdMS_TO_TICKS(500));

    /* 8. UDP Tunnel Opening */
    strncpy(modem_state, "CIPOPEN", sizeof(modem_state));
    snprintf(cmd, sizeof(cmd), "AT+CIPOPEN=0,\"UDP\",\"%s\",%d,%d\r\n",
                DEFAULT_MODEM_REMOTE_IP, DEFAULT_MODEM_REMOTE_PORT, DEFAULT_MODEM_LOCAL_PORT);
    modem_send(cmd);
    
    return modem_wait("CONNECT", 5000);
}

/**
 * @brief High-speed Data Mode Loop
 */
static void modem_run_data_mode(void)
{
    strncpy(modem_state, "CONNECTED", sizeof(modem_state));
    vTaskDelay(pdMS_TO_TICKS(500));
    status_led_set(0, LED_ON);

    while (1) {
        can_frame_t frame;
        /* Wait for incoming CAN frames with 25ms timeout */
        if (xQueueReceive(net_tx_queue, &frame, pdMS_TO_TICKS(25)) == pdPASS) {
            uint8_t pbuf[16];
            int len = panda_encode_frame(&frame, pbuf, sizeof(pbuf));
            if (len > 0) {
                HAL_UART_Transmit(&huart4, pbuf, (uint16_t)len, 10);
            }
        }

        /* Exit and retry if hardware status is lost OR if a UART error is detected. */
        if (HAL_GPIO_ReadPin(GSM_STAT_GPIO_Port, GSM_STAT_Pin) == GPIO_PIN_RESET ||
            huart4.ErrorCode != HAL_UART_ERROR_NONE) {
            break;
        }
    }
    
    status_led_set(0, LED_OFF);
}

/* --- Main Task Implementation --- */

/**
 * @brief Primary task owning the SIM7600 connection sequence
 */
void modem_task_entry(void *argument)
{
    (void)argument;
    
    /* 1. Static Power On
       Pull GSM_RESET High and GSM_FM High to properly power up ATU SIM7600.
       GSM_PWRKEY is driven LOW to initiate power-on sequence. */
    HAL_GPIO_WritePin(GSM_RESET_GPIO_Port, GSM_RESET_Pin, GPIO_PIN_SET);
    HAL_GPIO_WritePin(GSM_FM_GPIO_Port, GSM_FM_Pin, GPIO_PIN_SET);
    HAL_GPIO_WritePin(GSM_PWRKEY_GPIO_Port, GSM_PWRKEY_Pin, GPIO_PIN_RESET);
    
    modem_uart_dma_reinit(MODEM_AT_BAUDRATE);

    while (1) {
        status_led_set(0, LED_OFF);
        strncpy(modem_state, "WAITPWR", sizeof(modem_state));

        /* 2. Wait for GSM_STAT to go HIGH (Modem powered on) */
        while (HAL_GPIO_ReadPin(GSM_STAT_GPIO_Port, GSM_STAT_Pin) == GPIO_PIN_RESET) {
            vTaskDelay(pdMS_TO_TICKS(500));
        }

        strncpy(modem_state, "WAITRDY", sizeof(modem_state));

        /* 3. Wait for Modem to respond or send boot URCs (patient probing) */
        bool ready = false;
        while (!ready) {
            modem_send("AT\r\n");
            if (modem_wait("OK", 2000) || modem_check("RDY") || modem_check("SMS DONE")) {
                ready = true;
            } else {
                /* If STAT goes low again during probing, restart from top */
                if (HAL_GPIO_ReadPin(GSM_STAT_GPIO_Port, GSM_STAT_Pin) == GPIO_PIN_RESET) break;
                vTaskDelay(pdMS_TO_TICKS(1000));
            }
        }

        if (!ready) continue; /* Restart if STAT went low during probing */

        /* 4. Hardware Settle Delay */
        strncpy(modem_state, "SETTLE", sizeof(modem_state));
        vTaskDelay(pdMS_TO_TICKS(500));

        /* 5-8. Connection Sequence */
        if (modem_connect()) {
            /* 9. Data Mode Loop */
            modem_run_data_mode();
        } else {
            strncpy(modem_state, "ERROR", sizeof(modem_state));
            vTaskDelay(pdMS_TO_TICKS(5000));
        }
        
        /* Cooldown before retry */
        modem_uart_dma_reinit(MODEM_AT_BAUDRATE);
        vTaskDelay(pdMS_TO_TICKS(5000));
    }
}

#endif /* BOARD_HAS_MODEM */
