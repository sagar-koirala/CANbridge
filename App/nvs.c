/**
 * @file nvs.c
 * @brief Low-level Non-Volatile Storage (NVS) implementation for STM32L4.
 * @author sagar-koirala
 */

#include "nvs.h"
#include "app_config.h"
#include "can_driver.h"
#include "stm32l4xx_hal.h"
#include <string.h>

/**
 * @brief Calculate a simple 16-bit additive checksum of the configuration struct.
 * Excludes the checksum field itself.
 */
static uint16_t nvs_calculate_checksum(const nvs_config_t *cfg)
{
    const uint8_t *data = (const uint8_t *)cfg;
    uint16_t sum = 0;
    
    /* Sum all bytes up to but excluding the 2-byte checksum field at the end */
    for (size_t i = 0; i < sizeof(nvs_config_t) - 2; i++) {
        sum += data[i];
    }
    return sum;
}

void nvs_get_defaults(nvs_config_t *config)
{
    if (config == NULL) return;
    
    memset(config, 0, sizeof(nvs_config_t));
    config->magic = NVS_MAGIC;
    
    #if BOARD_HAS_MODEM
        strncpy(config->apn, DEFAULT_MODEM_APN, sizeof(config->apn) - 1);
        strncpy(config->remote_ip, DEFAULT_MODEM_REMOTE_IP, sizeof(config->remote_ip) - 1);
        config->remote_port = DEFAULT_MODEM_REMOTE_PORT;
        config->local_port = DEFAULT_MODEM_LOCAL_PORT;
        config->modem_auto_connect = 1; /* Default to auto-connect on boot */
    #endif

    #if CAN_SCAN_ENABLED
        config->can_scan_enabled = 1;
    #else
        config->can_scan_enabled = 0;
    #endif

    config->can_bitrate = (uint8_t)DEFAULT_CAN_BITRATE;
    config->checksum = nvs_calculate_checksum(config);
}

void nvs_load_config(nvs_config_t *config)
{
    if (config == NULL) return;
    
    /* 1. Directly read from flash memory address mapped in system memory space */
    const nvs_config_t *flash_cfg = (const nvs_config_t *)NVS_FLASH_PAGE_ADDR;
    
    /* 2. Verify magic number and checksum integrity */
    uint16_t calculated = nvs_calculate_checksum(flash_cfg);
    if (flash_cfg->magic == NVS_MAGIC && flash_cfg->checksum == calculated) {
        /* Config is valid, copy to active memory */
        memcpy(config, flash_cfg, sizeof(nvs_config_t));
    } else {
        /* Config is corrupt, blank, or unprogrammed. Populate defaults. */
        nvs_get_defaults(config);
        
        /* Attempt self-healing by writing the defaults back to Flash */
        nvs_save_config(config);
    }
}

bool nvs_save_config(const nvs_config_t *config)
{
    if (config == NULL) return false;
    
    /* Create a copy to update the checksum in place safely */
    nvs_config_t temp_cfg = *config;
    temp_cfg.checksum = nvs_calculate_checksum(&temp_cfg);
    
    /* 1. Unlock Flash for writing */
    HAL_FLASH_Unlock();
    
    /* 2. Clear any stale flags before erasing or programming */
    __HAL_FLASH_CLEAR_FLAG(FLASH_FLAG_ALL_ERRORS);
    
    /* 3. Erase the last page (Page 255 of Bank 2) */
    FLASH_EraseInitTypeDef erase_init;
    uint32_t page_error = 0;
    
    erase_init.TypeErase = FLASH_TYPEERASE_PAGES;
    erase_init.Banks = FLASH_BANK_2;
    erase_init.Page = 255; /* Page index 255 in Bank 2 (the 512th / very last page) */
    erase_init.NbPages = 1;
    
    if (HAL_FLASHEx_Erase(&erase_init, &page_error) != HAL_OK) {
        HAL_FLASH_Lock();
        return false;
    }
    
    /* 4. Write config 8 bytes (double-word) at a time */
    const uint64_t *src = (const uint64_t *)&temp_cfg;
    uint32_t dest = NVS_FLASH_PAGE_ADDR;
    size_t words = sizeof(nvs_config_t) / 8;
    
    for (size_t i = 0; i < words; i++) {
        if (HAL_FLASH_Program(FLASH_TYPEPROGRAM_DOUBLEWORD, dest, src[i]) != HAL_OK) {
            HAL_FLASH_Lock();
            return false;
        }
        dest += 8;
    }
    
    /* 5. Lock Flash back to prevent accidental corruption */
    HAL_FLASH_Lock();
    return true;
}
