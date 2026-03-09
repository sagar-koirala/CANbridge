/**
 * @file status_led.h
 * @brief Simplified LED feedback controller.
 * @author sagar-koirala
 */

#ifndef STATUS_LED_H
#define STATUS_LED_H

#include <stdint.h>
#include <stdbool.h>

typedef enum {
    LED_OFF,
    LED_ON,
    LED_TOGGLE_ONCE,  /* One-shot action, not a persistent mode */
    LED_BLINK_FAST,   /* 100ms persistent mode */
    LED_BLINK_SLOW,   /* 500ms persistent mode */
    LED_PULSE_ERR     /* 3 fast blinks then pause */
} led_mode_t;

void status_led_init(void);
void status_led_create_task(void);

/**
 * @brief Set the operating mode for a specific LED.
 * @param led_index  LED index (0 or 1).
 * @param mode       Pattern/state to apply.
 * @warning Must NOT be called from ISR context. Uses xTaskNotifyGive (task-safe only).
 *          LED_TOGGLE_ONCE performs a direct GPIO toggle and is also task-context only.
 */
void status_led_set(uint8_t led_index, led_mode_t mode);

#endif /* STATUS_LED_H */