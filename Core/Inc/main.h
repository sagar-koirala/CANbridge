/* USER CODE BEGIN Header */
/**
  ******************************************************************************
  * @file           : main.h
  * @brief          : Header for main.c file.
  *                   This file contains the common defines of the application.
  ******************************************************************************
  * @attention
  *
  * Copyright (c) 2026 STMicroelectronics.
  * All rights reserved.
  *
  * This software is licensed under terms that can be found in the LICENSE file
  * in the root directory of this software component.
  * If no LICENSE file comes with this software, it is provided AS-IS.
  *
  ******************************************************************************
  */
/* USER CODE END Header */

/* Define to prevent recursive inclusion -------------------------------------*/
#ifndef __MAIN_H
#define __MAIN_H

#ifdef __cplusplus
extern "C" {
#endif

/* Includes ------------------------------------------------------------------*/
#include "stm32l4xx_hal.h"

/* Private includes ----------------------------------------------------------*/
/* USER CODE BEGIN Includes */

/* USER CODE END Includes */

/* Exported types ------------------------------------------------------------*/
/* USER CODE BEGIN ET */

/* USER CODE END ET */

/* Exported constants --------------------------------------------------------*/
/* USER CODE BEGIN EC */

/* USER CODE END EC */

/* Exported macro ------------------------------------------------------------*/
/* USER CODE BEGIN EM */

/* USER CODE END EM */

/* Exported functions prototypes ---------------------------------------------*/
void Error_Handler(void);

/* USER CODE BEGIN EFP */

/* USER CODE END EFP */

/* Private defines -----------------------------------------------------------*/
#define USERLED2_Pin GPIO_PIN_0
#define USERLED2_GPIO_Port GPIOC
#define USERLED1_Pin GPIO_PIN_1
#define USERLED1_GPIO_Port GPIOC
#define GSM_DTR_Pin GPIO_PIN_2
#define GSM_DTR_GPIO_Port GPIOC
#define GSM_RI_Pin GPIO_PIN_3
#define GSM_RI_GPIO_Port GPIOC
#define GSM_FM_Pin GPIO_PIN_2
#define GSM_FM_GPIO_Port GPIOA
#define GSM_STAT_Pin GPIO_PIN_3
#define GSM_STAT_GPIO_Port GPIOA
#define GSM_PWRKEY_Pin GPIO_PIN_0
#define GSM_PWRKEY_GPIO_Port GPIOB
#define GSM_RESET_Pin GPIO_PIN_1
#define GSM_RESET_GPIO_Port GPIOB
#define MCU_USB_D_N_Pin GPIO_PIN_11
#define MCU_USB_D_N_GPIO_Port GPIOA
#define MCU_USB_D_P_Pin GPIO_PIN_12
#define MCU_USB_D_P_GPIO_Port GPIOA
#define SWDIO_Pin GPIO_PIN_13
#define SWDIO_GPIO_Port GPIOA
#define SWSCL_Pin GPIO_PIN_14
#define SWSCL_GPIO_Port GPIOA

/* USER CODE BEGIN Private defines */

/* USER CODE END Private defines */

#ifdef __cplusplus
}
#endif

#endif /* __MAIN_H */
