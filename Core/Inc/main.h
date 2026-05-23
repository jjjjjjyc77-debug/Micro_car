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
#include "stm32f4xx_hal.h"

/* Private includes ----------------------------------------------------------*/
/* USER CODE BEGIN Includes */
#include <stdio.h>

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

void HAL_TIM_MspPostInit(TIM_HandleTypeDef *htim);

/* Exported functions prototypes ---------------------------------------------*/
void Error_Handler(void);

/* USER CODE BEGIN EFP */
int _write(int file, char *ptr, int len);

/* USER CODE END EFP */

/* Private defines -----------------------------------------------------------*/

/* USER CODE BEGIN Private defines */
#define BTN_FORWARD_Pin GPIO_PIN_0
#define BTN_FORWARD_GPIO_Port GPIOC
#define BTN_LEFT_Pin GPIO_PIN_1
#define BTN_LEFT_GPIO_Port GPIOC
#define BTN_RIGHT_Pin GPIO_PIN_2
#define BTN_RIGHT_GPIO_Port GPIOC
#define BTN_BACKWARD_Pin GPIO_PIN_3
#define BTN_BACKWARD_GPIO_Port GPIOC
#define ENC_RIGHT_A_Pin GPIO_PIN_6
#define ENC_RIGHT_A_GPIO_Port GPIOC
#define ENC_RIGHT_B_Pin GPIO_PIN_7
#define ENC_RIGHT_B_GPIO_Port GPIOC
#define ENC_LEFT_A_Pin GPIO_PIN_6
#define ENC_LEFT_A_GPIO_Port GPIOB
#define ENC_LEFT_B_Pin GPIO_PIN_7
#define ENC_LEFT_B_GPIO_Port GPIOB
#define MOTOR_L_DIR_Pin GPIO_PIN_0
#define MOTOR_L_DIR_GPIO_Port GPIOB
#define MOTOR_R_DIR_Pin GPIO_PIN_1
#define MOTOR_R_DIR_GPIO_Port GPIOB

/* USER CODE END Private defines */

#ifdef __cplusplus
}
#endif

#endif /* __MAIN_H */
