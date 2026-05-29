/**
 * @file app_cmd.h
 * @brief Character-driven application command parser for custom configuration.
 * @author sagar-koirala
 */

#ifndef APP_CMD_H
#define APP_CMD_H

#include <stdint.h>
#include <stdbool.h>

/**
 * @brief Process a single byte from the USB serial input stream.
 * Intercepts commands starting with '$' and buffers them.
 * 
 * @param c Incoming character to evaluate.
 * @return true if the character was part of a '$' command (intercepted).
 *         false if the character is not part of a '$' command and should go to standard SLCAN.
 */
bool app_cmd_process_byte(uint8_t c);

#endif /* APP_CMD_H */
