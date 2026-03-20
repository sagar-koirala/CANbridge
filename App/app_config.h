/**
 * @file app_config.h
 * @brief Unified application and hardware configuration
 */

#ifndef APP_CONFIG_H
#define APP_CONFIG_H

#define BOARD_NAME          "ATUv1.0"
#define BOARD_HAS_MODEM     1

/* --- Hardware & Firmware Version --- */
#define HW_VERSION_STR      "1010"  /* ATU 1.0 */
#define FW_VERSION_STR      "0101"  /* v1.1 */

/* --- FreeRTOS Queue Depths --- */
#define CAN_RX_QUEUE_LEN    512
#define CAN_TX_QUEUE_LEN    512
#define SLCAN_TX_QUEUE_LEN  512
#define NET_TX_QUEUE_LEN    64

/* --- FreeRTOS Task Stack Sizes (Words) --- */
#define CAN_RX_TASK_STACK_SIZE  512
#define CAN_TX_TASK_STACK_SIZE  512
#define SLCAN_TASK_STACK_SIZE   512
#define LED_TASK_STACK_SIZE     128
#define MODEM_TASK_STACK_SIZE   768

/* --- CAN Configuration --- */
#define DEFAULT_CAN_BITRATE       CAN_BITRATE_250K
#define CAN_SCAN_ENABLED          1
#define CAN_SCAN_DWELL_MS         300

/* --- Status LED Configuration --- */
#define BOARD_HAS_LEDS            1

/* --- Modem Configuration (SIM7600) --- */
#if BOARD_HAS_MODEM
    #define DEFAULT_MODEM_APN         "internet"
    #define DEFAULT_MODEM_REMOTE_IP   "34.101.159.238"
    #define DEFAULT_MODEM_REMOTE_PORT 1338
    #define DEFAULT_MODEM_LOCAL_PORT  8888
    #define MODEM_AT_BAUDRATE         115200

    /* 
     * ATUv1.0 Hardware Limitation — PCB Logic Level Shifter Flaw
     * 
     * The hardware logic level shifter on the UART4 RX line (MCU RX ↔ SIM7600 TX)
     * is electrically unreliable above 115200 baud due to excessive rise-time delays
     * on the PCB design of ATUv1.0. At high speeds (921600 baud), MCU-side reception
     * is effectively blind/corrupted.
     * 
     * Consequently, in transparent data mode, the modem link operates as a blind, 
     * asymmetric TX-only stream (CAN ➔ UDP). We suspend circular DMA RX to prevent
     * noise-induced interrupt storms. Disconnects or modem resets are detected via 
     * the physical GSM_STAT GPIO pin and UART physical-layer framing/noise errors, 
     * not via AT-command parsing or response checking.
     */
    #define MODEM_DATA_BAUDRATE       921600
    #define MODEM_UDP_FLUSH_BYTES     400
#endif

#endif /* APP_CONFIG_H */
