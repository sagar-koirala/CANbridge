/**
 * @file status_led.c
 * @brief Highly optimized and event-driven LED feedback controller.
 * 
 * Manages two system LEDs with basic patterns for status and activity.
 * LED1 (Index 0): GSM/Network status
 * LED2 (Index 1): CAN bus status/activity
 * 
 * Wakes up dynamically on a FreeRTOS task notification when modes change,
 * and only ticks periodically when one or more LEDs are in a dynamic blinking mode.
 * Otherwise, the task remains completely suspended to save energy and CPU.
 * 
 * @author sagar-koirala
 */

#include "status_led.h"
#include "main.h"
#include "app_config.h"
#include "FreeRTOS.h"
#include "task.h"
#include <stdbool.h>

#if BOARD_HAS_LEDS

/**
 * @brief LED context tracking
 */
typedef struct {
    led_mode_t mode;
    uint32_t last_tick;
    uint32_t activity_ticks; /* Tick count when activity blink should end */
    uint8_t count;
    GPIO_TypeDef* port;
    uint16_t pin;
} led_ctx_t;

static led_ctx_t leds[2];

/* LED_PULSE_ERR timing constants (all counts are 150ms steps) */
#define ERR_PULSE_EDGES  6   /* 3 blinks = 6 toggle edges (ON/OFF pairs) */
#define ERR_PAUSE_STEPS  8   /* pause duration: 8 × 150ms = 1.2s           */
#define ERR_CYCLE_LEN   (ERR_PULSE_EDGES + ERR_PAUSE_STEPS) /* 14 steps total */

/* Static allocation for LED task */
static StackType_t led_task_stack[LED_TASK_STACK_SIZE];
static StaticTask_t led_task_struct;
static TaskHandle_t led_task_handle = NULL;

/**
 * @brief Initialize LED GPIOs and internal state
 */
void status_led_init(void)
{
    leds[0].port = USERLED1_GPIO_Port; leds[0].pin = USERLED1_Pin;
    leds[1].port = USERLED2_GPIO_Port; leds[1].pin = USERLED2_Pin;
    for(int i=0; i<2; i++) {
        leds[i].mode = LED_OFF;
        HAL_GPIO_WritePin(leds[i].port, leds[i].pin, GPIO_PIN_RESET);
    }
}

/**
 * @brief Set the operating mode for a specific LED
 * @param idx LED index (0 or 1)
 * @param mode Pattern/state mode
 */
void status_led_set(uint8_t idx, led_mode_t mode)
{
    if (idx >= 2) return;
    
    /* 
     * Handle one-shot actions as transparent. Toggle the hardware 
     * and return immediately without overwriting the persistent mode.
     */
    if (mode == LED_TOGGLE_ONCE) {
        /* If we have active traffic (RX/TX toggle) while in an error state,
         * clear the error state and return to normal activity blinking. */
        if (leds[idx].mode == LED_PULSE_ERR) {
            leds[idx].mode = LED_OFF;
        }

        /* Toggle the hardware immediately to register the visual transition */
        HAL_GPIO_TogglePin(leds[idx].port, leds[idx].pin);
        
        /* Schedule restoration to persistent state in 50ms */
        leds[idx].activity_ticks = xTaskGetTickCount() + pdMS_TO_TICKS(50);

        /* Wake up the task immediately so it can process the activity timeout */
        if (led_task_handle != NULL) {
            xTaskNotifyGive(led_task_handle);
        }
        return;
    }

    leds[idx].mode = mode;
    leds[idx].count = 0;
    leds[idx].activity_ticks = 0; /* Cancel any pending activity restoration */
    
    switch (mode) {
        case LED_OFF:
            HAL_GPIO_WritePin(leds[idx].port, leds[idx].pin, GPIO_PIN_RESET);
            break;
        case LED_ON:
            HAL_GPIO_WritePin(leds[idx].port, leds[idx].pin, GPIO_PIN_SET);
            break;
        default:
            /* Force to known OFF state for blink patterns to prevent inverted patterns */
            HAL_GPIO_WritePin(leds[idx].port, leds[idx].pin, GPIO_PIN_RESET);
            break;
    }

    /* Wake up the task immediately so it can re-evaluate its blocking timeout */
    if (led_task_handle != NULL) {
        xTaskNotifyGive(led_task_handle);
    }
}

/**
 * @brief Background task to handle LED blinking patterns
 */
static void status_led_task(void *argument)
{
    (void)argument;
    leds[0].last_tick = xTaskGetTickCount();
    leds[1].last_tick = xTaskGetTickCount() + pdMS_TO_TICKS(50); /* 50ms offset prevents phase-sync */
    
    while (1) {
        /* Determine if we need to wake up periodically or sleep indefinitely */
        bool has_dynamic_led = false;
        for (int i = 0; i < 2; i++) {
            if (leds[i].mode == LED_BLINK_FAST || 
                leds[i].mode == LED_BLINK_SLOW || 
                leds[i].mode == LED_PULSE_ERR  ||
                leds[i].activity_ticks != 0) {
                has_dynamic_led = true;
                break;
            }
        }
        
        /* 
         * If both LEDs are in static states (OFF/ON) with no pending activity,
         * block indefinitely until notified. Otherwise, poll at 20ms for high responsiveness.
         */
        uint32_t wait_ticks = has_dynamic_led ? pdMS_TO_TICKS(20) : portMAX_DELAY;
        ulTaskNotifyTake(pdTRUE, wait_ticks);
        
        uint32_t now = xTaskGetTickCount();
        for (int i = 0; i < 2; i++) {
            /* 1. Process active stretch-blink restoration */
            if (leds[i].activity_ticks != 0 && now >= leds[i].activity_ticks) {
                /* Restore the LED to its persistent mode state */
                if (leds[i].mode == LED_ON) {
                    HAL_GPIO_WritePin(leds[i].port, leds[i].pin, GPIO_PIN_SET);
                } else {
                    HAL_GPIO_WritePin(leds[i].port, leds[i].pin, GPIO_PIN_RESET);
                }
                leds[i].activity_ticks = 0;
            }

            /* 2. Process blinking patterns */
            switch (leds[i].mode) {
                case LED_BLINK_FAST:
                    if (now - leds[i].last_tick >= 100) {
                        HAL_GPIO_TogglePin(leds[i].port, leds[i].pin);
                        leds[i].last_tick = now;
                    }
                    break;
                case LED_BLINK_SLOW:
                    if (now - leds[i].last_tick >= 500) {
                        HAL_GPIO_TogglePin(leds[i].port, leds[i].pin);
                        leds[i].last_tick = now;
                    }
                    break;
                case LED_PULSE_ERR:
                    if (now - leds[i].last_tick >= 150) {
                        leds[i].last_tick = now;
                        leds[i].count++;
                        /* ERR_PULSE_EDGES toggles = 3 blinks, then hold OFF for ERR_PAUSE_STEPS */
                        if (leds[i].count <= ERR_PULSE_EDGES) {
                            HAL_GPIO_TogglePin(leds[i].port, leds[i].pin);
                        } else if (leds[i].count >= ERR_CYCLE_LEN) {
                            leds[i].count = 0;
                        } else {
                            HAL_GPIO_WritePin(leds[i].port, leds[i].pin, GPIO_PIN_RESET);
                        }
                    }
                    break;
                default: 
                    break;
            }
        }
    }
}

/**
 * @brief Create the background LED management task
 */
void status_led_create_task(void)
{
    led_task_handle = xTaskCreateStatic(status_led_task, "LED", LED_TASK_STACK_SIZE, NULL, 1, led_task_stack, &led_task_struct);
}

#else /* BOARD_HAS_LEDS == 0 */

void status_led_init(void) {}
void status_led_create_task(void) {}
void status_led_set(uint8_t idx, led_mode_t mode) { (void)idx; (void)mode; }

#endif /* BOARD_HAS_LEDS */