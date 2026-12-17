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

/* USER CODE END EFP */

/* Private defines -----------------------------------------------------------*/
#define LED_CLK_Pin GPIO_PIN_13
#define LED_CLK_GPIO_Port GPIOC
#define LED_DATA_Pin GPIO_PIN_14
#define LED_DATA_GPIO_Port GPIOC
#define PANCURRENT_Pin GPIO_PIN_0
#define PANCURRENT_GPIO_Port GPIOC
#define TILTCURRENT_Pin GPIO_PIN_1
#define TILTCURRENT_GPIO_Port GPIOC
#define LAMP_SWITCH_Pin GPIO_PIN_2
#define LAMP_SWITCH_GPIO_Port GPIOC
#define DEBUG_nRTS_Pin GPIO_PIN_3
#define DEBUG_nRTS_GPIO_Port GPIOC
#define DEBUG_TX_Pin GPIO_PIN_0
#define DEBUG_TX_GPIO_Port GPIOA
#define DEBUG_RX_Pin GPIO_PIN_1
#define DEBUG_RX_GPIO_Port GPIOA
#define PAN_TX_Pin GPIO_PIN_2
#define PAN_TX_GPIO_Port GPIOA
#define PAN_RX_Pin GPIO_PIN_3
#define PAN_RX_GPIO_Port GPIOA
#define NTC1_Pin GPIO_PIN_4
#define NTC1_GPIO_Port GPIOA
#define NTC2_Pin GPIO_PIN_5
#define NTC2_GPIO_Port GPIOA
#define NTC3_Pin GPIO_PIN_6
#define NTC3_GPIO_Port GPIOA
#define NTC4_Pin GPIO_PIN_7
#define NTC4_GPIO_Port GPIOA
#define PAN_WAKE_Pin GPIO_PIN_4
#define PAN_WAKE_GPIO_Port GPIOC
#define TILT_WAKE_Pin GPIO_PIN_5
#define TILT_WAKE_GPIO_Port GPIOC
#define PAN_CURRENT_TRIM_Pin GPIO_PIN_0
#define PAN_CURRENT_TRIM_GPIO_Port GPIOB
#define TILT_CURRENT_TRIM_Pin GPIO_PIN_1
#define TILT_CURRENT_TRIM_GPIO_Port GPIOB
#define PAN_PWM_EN_RIGHT_Pin GPIO_PIN_10
#define PAN_PWM_EN_RIGHT_GPIO_Port GPIOB
#define TILT_PWM_EN_LEFT_Pin GPIO_PIN_11
#define TILT_PWM_EN_LEFT_GPIO_Port GPIOB
#define TILT_PWM_EN_RIGHT_Pin GPIO_PIN_12
#define TILT_PWM_EN_RIGHT_GPIO_Port GPIOB
#define PAN_PWM_EN_LEFT_Pin GPIO_PIN_13
#define PAN_PWM_EN_LEFT_GPIO_Port GPIOB
#define PAN_SENSOR_EN_Pin GPIO_PIN_14
#define PAN_SENSOR_EN_GPIO_Port GPIOB
#define TILT_SENSOR_EN_Pin GPIO_PIN_15
#define TILT_SENSOR_EN_GPIO_Port GPIOB
#define PAN_ENDSTOP_Pin GPIO_PIN_6
#define PAN_ENDSTOP_GPIO_Port GPIOC
#define PAN_ENDSTOP_EXTI_IRQn EXTI9_5_IRQn
#define TILT_ENDSTOP_Pin GPIO_PIN_7
#define TILT_ENDSTOP_GPIO_Port GPIOC
#define TILT_ENDSTOP_EXTI_IRQn EXTI9_5_IRQn
#define PAN_nFAULT_Pin GPIO_PIN_8
#define PAN_nFAULT_GPIO_Port GPIOC
#define PAN_nFAULT_EXTI_IRQn EXTI9_5_IRQn
#define TILT_nFAULT_Pin GPIO_PIN_9
#define TILT_nFAULT_GPIO_Port GPIOC
#define TILT_nFAULT_EXTI_IRQn EXTI9_5_IRQn
#define PAN_PWM_RIGHT_Pin GPIO_PIN_8
#define PAN_PWM_RIGHT_GPIO_Port GPIOA
#define PAN_PWM_LEFT_Pin GPIO_PIN_9
#define PAN_PWM_LEFT_GPIO_Port GPIOA
#define TP4_Pin GPIO_PIN_10
#define TP4_GPIO_Port GPIOA
#define TILT_PWM_LEFT_Pin GPIO_PIN_15
#define TILT_PWM_LEFT_GPIO_Port GPIOA
#define GYRO_TX_Pin GPIO_PIN_10
#define GYRO_TX_GPIO_Port GPIOC
#define GYRO_RX_Pin GPIO_PIN_11
#define GYRO_RX_GPIO_Port GPIOC
#define TILT_TX_Pin GPIO_PIN_12
#define TILT_TX_GPIO_Port GPIOC
#define TILT_RX_Pin GPIO_PIN_2
#define TILT_RX_GPIO_Port GPIOD
#define TILT_PWM_RIGHT_Pin GPIO_PIN_3
#define TILT_PWM_RIGHT_GPIO_Port GPIOB
#define TP1_Pin GPIO_PIN_4
#define TP1_GPIO_Port GPIOB
#define TP2_Pin GPIO_PIN_5
#define TP2_GPIO_Port GPIOB
#define TP3_Pin GPIO_PIN_6
#define TP3_GPIO_Port GPIOB
#define EE_WP_Pin GPIO_PIN_9
#define EE_WP_GPIO_Port GPIOB

/* USER CODE BEGIN Private defines */

/* USER CODE END Private defines */

#ifdef __cplusplus
}
#endif

#endif /* __MAIN_H */
