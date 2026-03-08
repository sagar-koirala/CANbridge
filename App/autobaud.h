/**
 * @file autobaud.h
 * @brief CAN bus auto-baud detection interface.
 * @author sagar-koirala
 */

#ifndef AUTOBAUD_H
#define AUTOBAUD_H

#include "can_driver.h"

/**
 * @brief Performs a synchronous, blocking autobaud scan over standard CAN bitrates.
 * @note This function sweeps all standard bitrates in listen-only mode.
 *       It should be called when no other task is actively draining the CAN RX queue.
 * @return The detected bitrate, or CAN_BITRATE_UNKNOWN if not detected.
 */
can_bitrate_t autobaud_perform_scan(void);

#endif /* AUTOBAUD_H */
