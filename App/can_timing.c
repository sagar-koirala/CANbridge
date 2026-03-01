/**
 * @file can_timing.c
 * @brief CAN bit timing parameter calculator for STM32 bxCAN
 * 
 * Dynamically calculates the optimal Prescaler, BS1, and BS2 values to achieve 
 * a target bitrate with an 87.5% sample point, adapting to any APB1 clock frequency.
 * @author sagar-koirala
 */

#include "can_timing.h"
#include <stddef.h>

/* STM32 bxCAN Hardware Limits */
#define PRESCALER_MAX   1024
#define PRESCALER_MIN   1
#define BS1_MAX         16
#define BS1_MIN         1
#define BS2_MAX         8
#define BS2_MIN         1

/* Target sample point (87.5% is standard for automotive applications) */
#define SAMPLE_POINT_TARGET 875 /* 87.5% * 1000 */

/**
 * @brief Convert bitrate enum to frequency in Hz
 */
static uint32_t get_bitrate_hz(can_bitrate_t index)
{
    switch (index) {
        case CAN_BITRATE_10K:   return 10000;
        case CAN_BITRATE_20K:   return 20000;
        case CAN_BITRATE_50K:   return 50000;
        case CAN_BITRATE_100K:  return 100000;
        case CAN_BITRATE_125K:  return 125000;
        case CAN_BITRATE_250K:  return 250000;
        case CAN_BITRATE_500K:  return 500000;
        case CAN_BITRATE_800K:  return 800000;
        case CAN_BITRATE_1000K: return 1000000;
        default: return 0;
    }
}

/**
 * @brief Compute timing parameters for a given bit rate and APB1 clock
 * @param bitrate_enum Target bitrate
 * @param apb1_clock Current APB1 peripheral clock frequency (Hz)
 * @param config Output structure for HAL configuration
 * @return 0 on success, -1 if no valid timing found
 */
int can_timing_compute(can_bitrate_t bitrate_enum, uint32_t apb1_clock, can_timing_config_t *config)
{
    if (config == NULL) return -1;
    
    uint32_t target_baud = get_bitrate_hz(bitrate_enum);
    if (target_baud == 0 || apb1_clock == 0) return -1;

    int best_error = 1000000;
    int best_sp_error = 1000;
    can_timing_config_t best_cfg = {0};
    int found = 0;

    /* Iterate through possible prescalers to find best fit */
    for (int prescaler = PRESCALER_MIN; prescaler <= PRESCALER_MAX; prescaler++) {
        uint32_t clk_div_pre = apb1_clock / prescaler;
        uint32_t total_tq = clk_div_pre / target_baud;
        
        /* bxCAN requires 8 to 25 TQ per bit for reliable operation */
        if (total_tq < 8 || total_tq > 25) continue;
        
        uint32_t current_baud = clk_div_pre / total_tq;
        int baud_error = (int)target_baud - (int)current_baud;
        if (baud_error < 0) baud_error = -baud_error;

        /* Max 1% baud error allowed */
        if ((uint32_t)baud_error > (target_baud / 100)) continue; 

        /* Iterate through valid SEG2 values to find best sample point match */
        for (int seg2 = BS2_MIN; seg2 <= BS2_MAX; seg2++) {
            int seg1 = (int)total_tq - 1 - seg2; /* minus 1 for sync segment */
            
            if (seg1 < BS1_MIN || seg1 > BS1_MAX) continue;

            /* Evaluate sample point error */
            int actual_sp = ((1 + seg1) * 1000) / (int)total_tq;
            int sp_error = SAMPLE_POINT_TARGET - actual_sp;
            if (sp_error < 0) sp_error = -sp_error;

            /* Pick configuration with minimum baud error, then minimum sample point error */
            if (baud_error < best_error || (baud_error == best_error && sp_error < best_sp_error)) {
                best_error = baud_error;
                best_sp_error = sp_error;
                best_cfg.prescaler = prescaler;
                best_cfg.bs1 = seg1 - 1; /* BTR register field = (TQ count - 1); shifted by caller */
                best_cfg.bs2 = seg2 - 1;
                int sjw_tq = (seg2 > 4) ? 4 : seg2;
                best_cfg.sjw = sjw_tq - 1;
                found = 1;
            }
        }
    }

    if (found) {
        *config = best_cfg;
        return 0;
    }
    
    return -1;
}
