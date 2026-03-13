/**
 * @file modem.h
 * @brief Professional SIM7600 modem driver - FreeRTOS optimized.
 * @author sagar-koirala
 */

#ifndef MODEM_H
#define MODEM_H

#include "app_config.h"
#include <stddef.h>

#if BOARD_HAS_MODEM
void modem_task_entry(void *argument);
int modem_get_diag(char *buf, size_t bufsize);
#endif

#endif /* MODEM_H */
