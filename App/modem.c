/**
 * @file modem.c
 * @brief SIM7600 cellular modem driver.
 * @author sagar-koirala
 */

#include "modem.h"

#if BOARD_HAS_MODEM

#include "app_config.h"
#include "panda_encode.h"
#include "FreeRTOS.h"
#include "task.h"
#include "queue.h"
#include "main.h"
#include "status_led.h"
#include "can_driver.h"
#include <string.h>
#include <stdio.h>

/* --- Private Variables --- */

/* Saved modular hardware configuration references */
static modem_hw_config_t cfg;

/* Current macro operational state */
static modem_state_t current_state = MODEM_STATE_OFF;

/* RX: Circular DMA Reception Ring Buffer for AT Command Phase */
#define MODEM_DMA_RX_BUF_SIZE 512
static uint8_t modem_dma_rx_buf[MODEM_DMA_RX_BUF_SIZE];
static uint16_t last_dma_pos = 0;

/* RX: Persistent Response Accumulator for logical URC parsing */
#define AT_RSP_BUF_SIZE 1024
static char at_rsp_buf[AT_RSP_BUF_SIZE];
static uint16_t at_rsp_idx = 0;

/* --- Internal Helpers --- */

/**
 * @brief Reinitialize UART and circular DMA for the specified baud rate
 */
static void modem_uart_dma_reinit(uint32_t baud)
{
    if (cfg.huart == NULL) return;
    
    HAL_UART_Abort(cfg.huart);
    HAL_UART_DeInit(cfg.huart);
    
    cfg.huart->Init.BaudRate = baud;
    cfg.huart->Init.WordLength = UART_WORDLENGTH_8B;
    cfg.huart->Init.StopBits = UART_STOPBITS_1;
    cfg.huart->Init.Parity = UART_PARITY_NONE;
    cfg.huart->Init.Mode = UART_MODE_TX_RX;
    cfg.huart->Init.HwFlowCtl = UART_HWCONTROL_NONE;
    cfg.huart->Init.OverSampling = UART_OVERSAMPLING_16;
    cfg.huart->Init.OneBitSampling = UART_ONE_BIT_SAMPLE_DISABLE;
    cfg.huart->AdvancedInit.AdvFeatureInit = UART_ADVFEATURE_NO_INIT;
    
    HAL_UART_Init(cfg.huart);

    /* Explicitly clear any stale overrun or noise flags */
    __HAL_UART_CLEAR_FLAG(cfg.huart, UART_CLEAR_FEF | UART_CLEAR_NEF | UART_CLEAR_OREF);
    
    last_dma_pos = 0;
    at_rsp_idx = 0;
    at_rsp_buf[0] = '\0';
    
    HAL_UART_Receive_DMA(cfg.huart, modem_dma_rx_buf, MODEM_DMA_RX_BUF_SIZE);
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
 * @brief Non-blocking check for expected strings inside circular DMA buffer
 */
static bool modem_check(const char *expected)
{
    if (cfg.huart == NULL) return false;
    
    /* Auto-recovers from any UART framing or noise errors common during cold boots */
    if (cfg.huart->ErrorCode != HAL_UART_ERROR_NONE || 
        cfg.huart->hdmarx == NULL || 
        cfg.huart->hdmarx->State != HAL_DMA_STATE_BUSY) {
        modem_uart_dma_reinit(cfg.huart->Init.BaudRate);
        return false;
    }

    /* Update Accumulator from Circular DMA Ring */
    uint16_t current_pos = MODEM_DMA_RX_BUF_SIZE - (uint16_t)__HAL_DMA_GET_COUNTER(cfg.huart->hdmarx);
    
    while (last_dma_pos != current_pos) {
        uint8_t c = modem_dma_rx_buf[last_dma_pos];
        last_dma_pos = (last_dma_pos + 1) % MODEM_DMA_RX_BUF_SIZE;
        
        if (at_rsp_idx < (AT_RSP_BUF_SIZE - 1)) {
            at_rsp_buf[at_rsp_idx++] = (char)c;
            at_rsp_buf[at_rsp_idx] = '\0';
        } else {
            /* Slide window to keep last 512 bytes */
            memmove(at_rsp_buf, at_rsp_buf + 512, 512);
            at_rsp_idx = 512;
            at_rsp_buf[at_rsp_idx++] = (char)c;
            at_rsp_buf[at_rsp_idx] = '\0';
        }
    }
    
    return (strstr(at_rsp_buf, expected) != NULL);
}

/**
 * @brief Periodically polls the DMA buffer for expected strings up to timeout_ms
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
 * @brief Transmit AT command string over UART
 */
static void modem_send(const char *cmd)
{
    if (cfg.huart == NULL) return;
    modem_clear_rsp();
    HAL_UART_Transmit(cfg.huart, (uint8_t*)cmd, (uint16_t)strlen(cmd), 1000);
}

/**
 * @brief Core connection lifecycle and transition sequences
 */
static bool modem_connect(void)
{
    char cmd[128];

    current_state = MODEM_STATE_INITIALIZING;
    modem_send("ATE0\r\n"); modem_wait("OK", 1000);

    current_state = MODEM_STATE_REGISTERING;
    status_led_set(0, LED_BLINK_FAST);
    modem_send("AT+NETCLOSE\r\n"); modem_wait("OK", 2000);

    snprintf(cmd, sizeof(cmd), "AT+CGDCONT=1,\"IP\",\"%s\"\r\n", DEFAULT_MODEM_APN);
    modem_send(cmd); modem_wait("OK", 1000);

    modem_send("AT+CIPMODE=1\r\n"); modem_wait("OK", 1000);

    modem_send("AT+NETOPEN\r\n");
    if (!modem_wait("+NETOPEN: 0", 15000)) {
        modem_send("AT+NETOPEN?\r\n");
        if (!modem_wait("+NETOPEN: 1", 2000)) {
            return false;
        }
    }

    /* Upgrades physical speed temporarily (reverts to default 115200 on modem power-cycle) */
    snprintf(cmd, sizeof(cmd), "AT+IPREX=%d\r\n", MODEM_DATA_BAUDRATE);
    modem_send(cmd); modem_wait("OK", 1000);
    
    /* Reinitialize MCU UART silently to 921600 (RX is blind above 115200 due to shifter flaw) */
    modem_uart_dma_reinit(MODEM_DATA_BAUDRATE);
    vTaskDelay(pdMS_TO_TICKS(500));

    /* Open the transparent UDP socket connection blindly */
    current_state = MODEM_STATE_CONNECTING;
    snprintf(cmd, sizeof(cmd), "AT+CIPOPEN=0,\"UDP\",\"%s\",%d,%d\r\n",
                DEFAULT_MODEM_REMOTE_IP, DEFAULT_MODEM_REMOTE_PORT, DEFAULT_MODEM_LOCAL_PORT);
    modem_send(cmd);
    
    return modem_wait("CONNECT", 5000);
}

/**
 * @brief High-speed transparent transmission loop (TX-only)
 */
static void modem_run_data_mode(void)
{
    current_state = MODEM_STATE_CONNECTED;
    vTaskDelay(pdMS_TO_TICKS(500));
    status_led_set(0, LED_ON);

    while (1) {
        can_frame_t frame;
        /* Wait for incoming CAN frames with 25ms timeout */
        if (xQueueReceive(cfg.tx_queue, &frame, pdMS_TO_TICKS(25)) == pdPASS) {
            uint8_t pbuf[16];
            int len = panda_encode_frame(&frame, pbuf, sizeof(pbuf));
            if (len > 0) {
                HAL_UART_Transmit(cfg.huart, pbuf, (uint16_t)len, 10);
            }
        }

        /* Exit and retry if hardware status is lost OR if a UART error is detected. */
        if (HAL_GPIO_ReadPin(cfg.stat_port, cfg.stat_pin) == GPIO_PIN_RESET ||
            (cfg.huart != NULL && cfg.huart->ErrorCode != HAL_UART_ERROR_NONE)) {
            break;
        }
    }
    
    status_led_set(0, LED_PULSE_ERR);
}

/* --- Public Modular APIs --- */

/**
 * @brief Initialize modular hardware parameters
 */
void modem_init(const modem_hw_config_t *config)
{
    if (config != NULL) {
        cfg = *config;
    }
    current_state = MODEM_STATE_OFF;
}

/**
 * @brief Background task orchestration thread
 */
void modem_task_entry(void *argument)
{
    (void)argument;
    
    if (cfg.huart == NULL) {
        while (1) vTaskDelay(portMAX_DELAY);
    }

    /* Initial Power-on Sequencing */
    HAL_GPIO_WritePin(cfg.reset_port, cfg.reset_pin, GPIO_PIN_SET);
    HAL_GPIO_WritePin(cfg.fm_port, cfg.fm_pin, GPIO_PIN_SET);
    HAL_GPIO_WritePin(cfg.pwrkey_port, cfg.pwrkey_pin, GPIO_PIN_RESET);
    
    modem_uart_dma_reinit(MODEM_AT_BAUDRATE);

    while (1) {
        status_led_set(0, LED_OFF);
        current_state = MODEM_STATE_INITIALIZING;

        /* Wait for GSM_STAT to go HIGH (Modem booted) */
        while (HAL_GPIO_ReadPin(cfg.stat_port, cfg.stat_pin) == GPIO_PIN_RESET) {
            vTaskDelay(pdMS_TO_TICKS(500));
        }

        current_state = MODEM_STATE_INITIALIZING;

        /* Patiently probe interface until OK or boot URCs are intercepted. */
        bool ready = false;
        while (!ready) {
            modem_send("AT\r\n");
            if (modem_wait("OK", 2000) || modem_check("RDY") || modem_check("SMS DONE")) {
                ready = true;
            } else {
                if (HAL_GPIO_ReadPin(cfg.stat_port, cfg.stat_pin) == GPIO_PIN_RESET) break;
                vTaskDelay(pdMS_TO_TICKS(1000));
            }
        }

        if (!ready) continue;

        current_state = MODEM_STATE_INITIALIZING;
        vTaskDelay(pdMS_TO_TICKS(500));

        if (modem_connect()) {
            modem_run_data_mode();
        } else {
            current_state = MODEM_STATE_FAULT;
            status_led_set(0, LED_PULSE_ERR);
            vTaskDelay(pdMS_TO_TICKS(5000));
        }
        
        /* Reset and cooldown at standard AT Baudrate */
        modem_uart_dma_reinit(MODEM_AT_BAUDRATE);
        vTaskDelay(pdMS_TO_TICKS(5000));
    }
}

#endif /* BOARD_HAS_MODEM */
