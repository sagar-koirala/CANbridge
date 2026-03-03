/**
 * @file autobaud.h
 * @brief CAN bus auto-baud detection lifecycle management.
 * @author sagar-koirala
 */

#ifndef AUTOBAUD_H
#define AUTOBAUD_H

#include <stdbool.h>

/**
 * @brief Start the autobaud detection task.
 */
void autobaud_start(void);

/**
 * @brief Stop the autobaud detection task.
 */
void autobaud_stop(void);

/**
 * @brief Check if an autobaud scan is currently in progress.
 */
bool autobaud_is_running(void);

/**
 * @brief Notify the autobaud task that a frame has been received.
 */
void autobaud_notify_frame(void);

/**
 * @brief Task entry point (internal use).
 */
void autobaud_task_entry(void *argument);

#endif /* AUTOBAUD_H */
