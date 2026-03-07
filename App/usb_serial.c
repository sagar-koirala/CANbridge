/**
 * @file usb_serial.c
 * @brief USB CDC communication driver with ring buffer isolation
 * 
 * Provides a non-blocking interface for USB CDC TX and RX using ring buffers 
 * to decouple application logic from the USB interrupt context.
 * @author sagar-koirala
 */

#include "usb_serial.h"
#include "util_ringbuffer.h"
#include "usbd_cdc_if.h"
#include "stm32l4xx_hal.h"
#include <string.h>

/* RX Buffer: Host -> MCU */
#define USB_RX_BUF_SIZE 2048
static uint8_t rx_mem[USB_RX_BUF_SIZE];
static ring_buffer_t rx_rb;

/* TX Buffer: MCU -> Host */
#define USB_TX_BUF_SIZE 8192
#define USB_TX_CHUNK_SIZE 64
static uint8_t tx_mem[USB_TX_BUF_SIZE];
static ring_buffer_t tx_rb;

static volatile bool tx_busy = false;
static uint8_t tx_chunk[USB_TX_CHUNK_SIZE];
static uint16_t tx_chunk_len = 0;
static uint32_t rx_overrun_count = 0;

/**
 * @brief Initialize USB serial buffers
 */
void usb_serial_init(void)
{
    ring_buffer_init(&rx_rb, rx_mem, sizeof(rx_mem));
    ring_buffer_init(&tx_rb, tx_mem, sizeof(tx_mem));
    tx_busy = false;
    tx_chunk_len = 0;
    rx_overrun_count = 0;
}

/**
 * @brief Write data to USB TX buffer (Non-blocking)
 * @return Number of bytes accepted
 */
int usb_serial_write(const uint8_t *data, size_t len)
{
    if (len == 0) return 0;

    size_t written = ring_buffer_write(&tx_rb, data, len);
    
    /* Initiate transmission if the physical peripheral is idle */
    bool should_start = false;
    __disable_irq();
    if (!tx_busy) {
        tx_busy = true;
        should_start = true;
    }
    __enable_irq();

    if (should_start) {
        /* 
         * Mask USB interrupt to prevent the ISR from entering the callback 
         * concurrently with this application-side call.
         */
        HAL_NVIC_DisableIRQ(OTG_FS_IRQn);
        usb_serial_tx_complete_callback();
        HAL_NVIC_EnableIRQ(OTG_FS_IRQn);
    }
    
    return (int)written;
}

/**
 * @brief Read a single byte from USB RX buffer
 * @return 0 on success, -1 if empty
 */
int usb_serial_read(uint8_t *byte)
{
    if (ring_buffer_get(&rx_rb, byte)) {
        return 0;
    }
    return -1;
}

/**
 * @brief Get USB RX overrun count
 */
uint32_t usb_serial_get_overrun_count(void)
{
    return rx_overrun_count;
}

/**
 * @brief Reset diagnostic counters
 */
void usb_serial_reset_counters(void)
{
    rx_overrun_count = 0;
}

/**
 * @brief USB RX Callback (Called from USBD CDC Interrupt)
 */
void usb_serial_rx_callback(uint8_t *buf, uint32_t len)
{
    for (uint32_t i = 0; i < len; i++) {
        if (!ring_buffer_put(&rx_rb, buf[i])) {
            rx_overrun_count++;
        }
    }
}

/**
 * @brief USB TX Complete Callback (Initiates next chunk)
 * 
 * Note: This can be called from both application context (via usb_serial_write) 
 * and ISR context (USB TX complete interrupt). The application context calls 
 * are protected by a critical section in usb_serial_write.
 */
void usb_serial_tx_complete_callback(void)
{
    /*
     * tx_chunk_len > 0 means a previous CDC_Transmit_FS returned BUSY and the
     * chunk was retained for retry. Skip refilling from the ring buffer and
     * attempt to retransmit the same chunk. If tx_chunk_len == 0, the previous
     * transfer completed successfully — refill from the TX ring buffer.
     */
    if (tx_chunk_len == 0) {
        while (tx_chunk_len < (USB_TX_CHUNK_SIZE - 1)) {
            uint8_t b;
            if (ring_buffer_get(&tx_rb, &b)) {
                tx_chunk[tx_chunk_len++] = b;
            } else {
                break;
            }
        }
    }

    /* 
     * Dispatch to HAL USB stack. If the peripheral is BUSY, we leave 
     * tx_busy = true and tx_chunk_len > 0. The actual CDC_TransmitCplt_FS 
     * interrupt will fire when the current in-flight transfer completes, 
     * which will trigger a retry via this callback.
     */
    if (tx_chunk_len > 0) {
        if (CDC_Transmit_FS(tx_chunk, tx_chunk_len) == USBD_OK) {
            tx_chunk_len = 0;
        } else {
            /* 
             * Transmission failed (e.g. device not configured). 
             * Reset busy flag so we don't get deadlocked. 
             */
            tx_busy = false;
        }
    } else {
        tx_busy = false;
    }
}
