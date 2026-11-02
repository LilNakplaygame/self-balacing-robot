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
#include "stm32f1xx_hal.h"

/* Private includes ----------------------------------------------------------*/
/* USER CODE BEGIN Includes */

/* USER CODE END Includes */

/* Exported types ------------------------------------------------------------*/
/* USER CODE BEGIN ET */

/* USER CODE END ET */

/* Exported constants --------------------------------------------------------*/
/* USER CODE BEGIN EC */
extern DMA_HandleTypeDef hdma_i2c1_rx;
extern TIM_HandleTypeDef htim1;
extern volatile uint32_t g_dt_us;
extern volatile float g_dt_sec;
/* USER CODE END EC */

/* Exported macro ------------------------------------------------------------*/
/* USER CODE BEGIN EM */
#ifndef CONTROL_LOOP_FREQ_HZ
#define CONTROL_LOOP_FREQ_HZ           200U   /* 200U (5ms, 5000us) or 500U (2ms, 2000us) */
#endif
/* USER CODE END EM */

/* Exported functions prototypes ---------------------------------------------*/
void Error_Handler(void);

/* USER CODE BEGIN EFP */

/* USER CODE END EFP */

/* Private defines -----------------------------------------------------------*/
#define LED_Pin GPIO_PIN_13
#define LED_GPIO_Port GPIOC

/* USER CODE BEGIN Private defines */
/* L298N Motor Driver Pin Definitions */
#define MOTOR1_ENA_PIN       GPIO_PIN_8
#define MOTOR1_ENA_PORT      GPIOB
#define MOTOR1_ENA_Pin       MOTOR1_ENA_PIN
#define MOTOR1_ENA_GPIO_Port MOTOR1_ENA_PORT

#define MOTOR2_ENB_PIN       GPIO_PIN_9
#define MOTOR2_ENB_PORT      GPIOB
#define MOTOR2_ENB_Pin       MOTOR2_ENB_PIN
#define MOTOR2_ENB_GPIO_Port MOTOR2_ENB_PORT

#define MOTOR1_IN1_PIN       GPIO_PIN_12
#define MOTOR1_IN1_PORT      GPIOB
#define MOTOR1_IN1_Pin       MOTOR1_IN1_PIN
#define MOTOR1_IN1_GPIO_Port MOTOR1_IN1_PORT

#define MOTOR1_IN2_PIN       GPIO_PIN_13
#define MOTOR1_IN2_PORT      GPIOB
#define MOTOR1_IN2_Pin       MOTOR1_IN2_PIN
#define MOTOR1_IN2_GPIO_Port MOTOR1_IN2_PORT

#define MOTOR2_IN3_PIN       GPIO_PIN_14
#define MOTOR2_IN3_PORT      GPIOB
#define MOTOR2_IN3_Pin       MOTOR2_IN3_PIN
#define MOTOR2_IN3_GPIO_Port MOTOR2_IN3_PORT

#define MOTOR2_IN4_PIN       GPIO_PIN_15
#define MOTOR2_IN4_PORT      GPIOB
#define MOTOR2_IN4_Pin       MOTOR2_IN4_PIN
#define MOTOR2_IN4_GPIO_Port MOTOR2_IN4_PORT

/* JGB37-520 Encoder Pin Definitions */
#define ENCODER1_CH1_PIN     GPIO_PIN_0
#define ENCODER1_CH1_PORT    GPIOA
#define ENCODER1_CH1_Pin     ENCODER1_CH1_PIN
#define ENCODER1_CH1_GPIO_Port ENCODER1_CH1_PORT

#define ENCODER1_CH2_PIN     GPIO_PIN_1
#define ENCODER1_CH2_PORT    GPIOA
#define ENCODER1_CH2_Pin     ENCODER1_CH2_PIN
#define ENCODER1_CH2_GPIO_Port ENCODER1_CH2_PORT

#define ENCODER2_CH1_PIN     GPIO_PIN_6
#define ENCODER2_CH1_PORT    GPIOA
#define ENCODER2_CH1_Pin     ENCODER2_CH1_PIN
#define ENCODER2_CH1_GPIO_Port ENCODER2_CH1_PORT

#define ENCODER2_CH2_PIN     GPIO_PIN_7
#define ENCODER2_CH2_PORT    GPIOA
#define ENCODER2_CH2_Pin     ENCODER2_CH2_PIN
#define ENCODER2_CH2_GPIO_Port ENCODER2_CH2_PORT


/* USER CODE END Private defines */

#ifdef __cplusplus
}
#endif

#endif /* __MAIN_H */
