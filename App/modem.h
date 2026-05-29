/**
 * @file modem.h
 * @brief Cellular modem driver interface.
 * @author sagar-koirala
 */

#ifndef MODEM_H
#define MODEM_H

#include "app_config.h"
#include "stm32l4xx_hal.h"
#include "FreeRTOS.h"
#include "queue.h"
#include <stddef.h>
#include <stdint.h>
#include <stdbool.h>

#include "nvs.h"

#if BOARD_HAS_MODEM

/**
 * @brief Modem operational states
 */
typedef enum {
    MODEM_STATE_OFF,          /*!< Powered off */
    MODEM_STATE_INITIALIZING, /*!< Powering on and verifying AT interface */
    MODEM_STATE_REGISTERING,  /*!< Registering to network and setting up APN */
    MODEM_STATE_CONNECTING,   /*!< Opening remote UDP socket */
    MODEM_STATE_CONNECTED,    /*!< Socket connected, streaming data */
    MODEM_STATE_FAULT         /*!< Connection dropped or fault state */
} modem_state_t;

/**
 * @brief Modem hardware configuration structure
 */
typedef struct {
    UART_HandleTypeDef *huart;
    GPIO_TypeDef *stat_port;
    uint16_t stat_pin;
    GPIO_TypeDef *pwrkey_port;
    uint16_t pwrkey_pin;
    GPIO_TypeDef *reset_port;
    uint16_t reset_pin;
    GPIO_TypeDef *fm_port;
    uint16_t fm_pin;
    QueueHandle_t tx_queue;
    const nvs_config_t *nvs_cfg; /*!< Pointer to active configuration store */
} modem_hw_config_t;

/**
 * @brief Initialize modem configuration
 * @param config Pointer to MCU-side hardware reference configuration
 */
void modem_init(const modem_hw_config_t *config);

/**
 * @brief Modem task entry point
 * @param argument Thread parameter (optional)
 */
void modem_task_entry(void *argument);

#endif /* BOARD_HAS_MODEM */

#endif /* MODEM_H */
