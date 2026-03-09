/**
 * @file usb_serial.h
 * @brief USB CDC communication driver with ring buffer isolation.
 * @author sagar-koirala
 */

#ifndef USB_SERIAL_H
#define USB_SERIAL_H

#include <stdint.h>
#include <stddef.h>
#include <stdbool.h>

void usb_serial_init(void);
int usb_serial_write(const uint8_t *data, size_t len);
int usb_serial_read(uint8_t *byte);
uint32_t usb_serial_get_overrun_count(void);
void usb_serial_reset_counters(void);

/* Callback registered by the application orchestration to handle fast notifications from ISR */
typedef void (*usb_serial_rx_notify_t)(void *pxHigherPriorityTaskWoken);
void usb_serial_set_rx_notify_callback(usb_serial_rx_notify_t cb);

/* Callbacks for USB stack (called from usbd_cdc_if.c) */
void usb_serial_rx_callback(uint8_t *buf, uint32_t len);
void usb_serial_tx_complete_callback(void);

#endif /* USB_SERIAL_H */
