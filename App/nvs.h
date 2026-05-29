/**
 * @file nvs.h
 * @brief Low-level Non-Volatile Storage (NVS) interface for STM32L4.
 * @author sagar-koirala
 */

#ifndef NVS_H
#define NVS_H

#include <stdint.h>
#include <stdbool.h>

#define NVS_MAGIC            0x43425F4D  /* 'CB_M' (CANBridge Modem) */
#define NVS_FLASH_PAGE_ADDR  0x080FF800  /* Page 511 (very last page in 1MB STM32L476RG Flash) */

/**
 * @brief Unified Non-Volatile Configuration Structure
 * Total size is exactly 128 bytes, double-word aligned for STM32L4.
 */
typedef struct {
    uint32_t magic;             /*!< Magic marker to verify config validity */
    char apn[32];               /*!< Null-terminated Cellular APN string */
    char remote_ip[64];         /*!< Null-terminated Remote IP or Domain string */
    uint16_t remote_port;       /*!< Remote server target UDP port */
    uint16_t local_port;        /*!< Local modem source UDP port */
    uint8_t modem_auto_connect; /*!< 0 = Manual connect, 1 = Auto-connect on boot */
    uint8_t can_scan_enabled;   /*!< 0 = Manual bitrate, 1 = Auto-scan on boot */
    uint8_t can_bitrate;        /*!< Default CAN bitrate (can_bitrate_t index 0-8) */
    uint8_t reserved[19];       /*!< Padding/Reserved to maintain 8-byte alignment */
    uint16_t checksum;          /*!< Additive checksum for data integrity (must be at the very end) */
} __attribute__((packed, aligned(8))) nvs_config_t;

/**
 * @brief Load configuration from flash NVS.
 * If flash content is invalid or corrupt, initializes memory with compile-time defaults.
 * @param config Pointer to destination configuration struct.
 */
void nvs_load_config(nvs_config_t *config);

/**
 * @brief Save configuration directly to STM32L4 internal Flash.
 * @param config Pointer to the configuration struct to program.
 * @return true if write succeeded, false if flash error occurred.
 */
bool nvs_save_config(const nvs_config_t *config);

/**
 * @brief Populate configuration struct with default values from app_config.h.
 * @param config Pointer to destination configuration struct.
 */
void nvs_get_defaults(nvs_config_t *config);

#endif /* NVS_H */
