/**
 * @file app_config.h
 * @brief Unified application and hardware configuration
 */

#ifndef APP_CONFIG_H
#define APP_CONFIG_H

#define BOARD_NAME          "ATUv1.0"
#define BOARD_HAS_MODEM     0

/* --- Hardware & Firmware Version --- */
#define HW_VERSION_STR      "1010"  /* ATU 1.0 */
#define FW_VERSION_STR      "0101"  /* v1.1 */

/* --- CAN Configuration --- */
#define DEFAULT_CAN_BITRATE       CAN_BITRATE_250K

#endif /* APP_CONFIG_H */
