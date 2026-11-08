/* USER CODE BEGIN Header */
/**
  ******************************************************************************
  * @file           : main.c
  * @brief          : Main program body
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
/* Includes ------------------------------------------------------------------*/
#include "main.h"

/* Private includes ----------------------------------------------------------*/
/* USER CODE BEGIN Includes */
#include "l298n_motor.h"
#include "mpu9250.h"
#include "encoder.h"
#include "balance_controller.h"
#include "Fusion.h"
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <stdbool.h>
#include "FreeRTOS.h"
#include "task.h"

/* USER CODE END Includes */

/* Private typedef -----------------------------------------------------------*/
/* USER CODE BEGIN PTD */

/* USER CODE END PTD */

/* Private define ------------------------------------------------------------*/
/* USER CODE BEGIN PD */

/* USER CODE END PD */

/* Private macro -------------------------------------------------------------*/
/* USER CODE BEGIN PM */

/* USER CODE END PM */

/* Private variables ---------------------------------------------------------*/
I2C_HandleTypeDef hi2c1;
UART_HandleTypeDef huart1;

/* USER CODE BEGIN PV */
TIM_HandleTypeDef htim1;
TIM_HandleTypeDef htim2;
TIM_HandleTypeDef htim3;
TIM_HandleTypeDef htim4;
volatile uint32_t g_dt_us = 5000U;
volatile float g_dt_sec = 0.005f;
static uint32_t s_last_cyccnt = 0U;
MPU9250_t mpu9250;
#define UART_RX_BUFFER_SIZE  64U
static uint8_t s_rx_char = 0U;
static char s_uart_rx_buf[UART_RX_BUFFER_SIZE];
static uint8_t s_uart_rx_idx = 0U;
static char s_cmd_pending_buf[UART_RX_BUFFER_SIZE];
static volatile bool s_cmd_ready = false;

typedef enum {
  ROBOT_CMD_STOP = 0,
  ROBOT_CMD_FORWARD = 1,
  ROBOT_CMD_BACKWARD = 2,
  ROBOT_CMD_LEFT = 3,
  ROBOT_CMD_RIGHT = 4
} RobotCommand_t;

volatile RobotCommand_t g_robot_cmd = ROBOT_CMD_STOP;
volatile int16_t g_current_pwm_l = 0;
volatile int16_t g_current_pwm_r = 0;
BalanceController_t g_balance_ctrl;
/* USER CODE END PV */

/* Private function prototypes -----------------------------------------------*/
void SystemClock_Config(void);
static void MX_GPIO_Init(void);
static void MX_USART1_UART_Init(void);
static void MX_I2C1_Init(void);
/* USER CODE BEGIN PFP */
static HAL_StatusTypeDef DWT_Init(void);
static inline uint32_t DWT_GetCycles(void);
static void MX_TIM1_Init(void);
static void MX_TIM2_Init(void);
static void MX_TIM3_Init(void);
static void MX_TIM4_Init(void);
static void StartBalanceTask(void *argument);
static void StartTelemetryTask(void *argument);

/* USER CODE END PFP */

/* Private user code ---------------------------------------------------------*/
/* USER CODE BEGIN 0 */

/* USER CODE END 0 */

/**
  * @brief  The application entry point.
  * @retval int
  */
int main(void)
{

  /* USER CODE BEGIN 1 */

  /* USER CODE END 1 */

  /* MCU Configuration--------------------------------------------------------*/

  /* Reset of all peripherals, Initializes the Flash interface and the Systick. */
  HAL_Init();

  /* USER CODE BEGIN Init */

  /* USER CODE END Init */

  /* Configure the system clock */
  SystemClock_Config();

  /* USER CODE BEGIN SysInit */

  /* USER CODE END SysInit */

  /* Initialize all configured peripherals */
  MX_GPIO_Init();
  MX_USART1_UART_Init();

  /* Power-On Self-Test (POST): Blink LED PC13 3 times to confirm STM32 core is ALIVE */
  for (uint8_t i = 0; i < 3; i++)
  {
    HAL_GPIO_WritePin(LED_GPIO_Port, LED_Pin, GPIO_PIN_RESET); /* LED ON */
    HAL_Delay(100);
    HAL_GPIO_WritePin(LED_GPIO_Port, LED_Pin, GPIO_PIN_SET);   /* LED OFF */
    HAL_Delay(100);
  }

  /* Immediate UART Banner to ESP32 / Dashboard */
  HAL_UART_Transmit(&huart1, (uint8_t *)"\r\n=========================================\r\n", 45, 100);
  HAL_UART_Transmit(&huart1, (uint8_t *)"[SYSTEM] STM32F103 SELF-BALANCING ROBOT\r\n", 41, 100);
  HAL_UART_Transmit(&huart1, (uint8_t *)"=========================================\r\n", 43, 100);

  /* 1. Initialize I2C1 peripheral handle & configuration first (Sets hi2c1.Instance = I2C1) */
  MX_I2C1_Init();

  /* 2. Execute I2C Bus Hang Recovery (9-Clock Pulses) now that Instance is valid */
  (void)MPU9250_ClearBus_Recovery();
  /* USER CODE BEGIN 2 */
  MX_TIM4_Init();
  MX_TIM2_Init();
  MX_TIM3_Init();

  /* Initialize DWT Cycle Counter for microsecond dt measurement */
  if (DWT_Init() != HAL_OK)
  {
    HAL_UART_Transmit(&huart1, (uint8_t *)"[DWT] ERROR: CYCCNT failed to start!\r\n", 40, 100);
  }
  else
  {
    char dwt_msg[64];
    int dlen = snprintf(dwt_msg, sizeof(dwt_msg),
                        "[DWT] SUCCESS: CYCCNT Running @ %lu Hz\r\n",
                        (unsigned long)SystemCoreClock);
    if (dlen > 0)
    {
      HAL_UART_Transmit(&huart1, (uint8_t *)dwt_msg, (uint16_t)dlen, 100);
    }
  }

  /* Initialize Hardware Timer 1 (200Hz Control Loop Timebase / Microsecond Profiling) */
  MX_TIM1_Init();
  (void)HAL_TIM_Base_Start(&htim1);

  if (Motor_Init(&htim4) != HAL_OK)
  {
    Error_Handler();
  }
  /* Đảo chiều cả hai động cơ so với cấu hình trước. */
  Motor_SetInverted(MOTOR_1, true);
  Motor_SetInverted(MOTOR_2, false);
  Motor_SetSpeedBoth(0, 0);

  /* Đồng bộ Encoder: Đảo dấu để khi xe chạy tiến thì cả 2 encoder cùng đếm dương */
  if (Encoder_Init(ENCODER_LEFT, &htim2, true) != HAL_OK)
  {
    Error_Handler();
  }
  if (Encoder_Init(ENCODER_RIGHT, &htim3, false) != HAL_OK)
  {
    Error_Handler();
  }
  char lpf_status_msg[96];
  int lpf_stat_len = snprintf(lpf_status_msg, sizeof(lpf_status_msg),
                             "[ENCODER] SimpleFOC LPF (25Hz / Tf=6.4ms): %s (Send 'O' via UART to toggle)\r\n",
                             Encoder_LPF_IsEnabled(ENCODER_LEFT) ? "ENABLED" : "DISABLED (RAW)");
  if (lpf_stat_len > 0)
  {
    HAL_UART_Transmit(&huart1, (uint8_t *)lpf_status_msg, (uint16_t)lpf_stat_len, 100);
  }
  HAL_UART_Receive_IT(&huart1, &s_rx_char, 1); // Enabling interrupt receive

  /* Probe & Initialize MPU-9250 on I2C1 (PB6=SCL, PB7=SDA) */
  HAL_UART_Transmit(&huart1, (uint8_t *)"\r\n--- MPU-9250 I2C Initialization ---\r\n", 40, 100);
  MPU9250_Status_t mpu_status = MPU9250_Init(&mpu9250, &hi2c1, 0x68);
  if (mpu_status == MPU9250_STATUS_OK)
  {
    /* PC13 is active-LOW on STM32 Blue Pill -> Reset pin to turn ON LED */
    HAL_GPIO_WritePin(LED_GPIO_Port, LED_Pin, GPIO_PIN_RESET);
    char init_msg[80];
    int len = snprintf(init_msg, sizeof(init_msg),
                       "[MPU9250] SUCCESS: Device found at 0x%02X! WHO_AM_I = 0x%02X\r\n",
                       (unsigned int)(mpu9250.i2c_addr >> 1), mpu9250.who_am_i);
    if (len > 0)
    {
      HAL_UART_Transmit(&huart1, (uint8_t *)init_msg, (uint16_t)len, 100);
    }

    /* Configure DLPF: 184Hz mode (Gyro delay 2.9ms, Accel delay 5.8ms) for low latency */
    (void)MPU9250_SetDLPF(&mpu9250, MPU9250_DLPF_184HZ);

    /* Calibrate zero-rate Gyro Offset while stationary (300 samples ≈ 1.5s at 200Hz) */
    HAL_UART_Transmit(&huart1, (uint8_t *)"[MPU9250] Calibrating Gyro (Keep robot stationary)...\r\n", 56, 100);
    if (MPU9250_CalibrateGyro(&mpu9250, 300) == MPU9250_STATUS_OK)
    {
      char cal_msg[128];
      int32_t gx_x100 = (int32_t)(mpu9250.gyro_offset[0] * 100.0f);
      int32_t gy_x100 = (int32_t)(mpu9250.gyro_offset[1] * 100.0f);
      int32_t gz_x100 = (int32_t)(mpu9250.gyro_offset[2] * 100.0f);
      int cal_len = snprintf(cal_msg, sizeof(cal_msg),
                             "[MPU9250] Gyro Calibrated! Bias: X=%ld.%02ld, Y=%ld.%02ld, Z=%ld.%02ld dps\r\n",
                             (long)(gx_x100 / 100), (long)labs((long)(gx_x100 % 100)),
                             (long)(gy_x100 / 100), (long)labs((long)(gy_x100 % 100)),
                             (long)(gz_x100 / 100), (long)labs((long)(gz_x100 % 100)));
      if (cal_len > 0)
      {
        HAL_UART_Transmit(&huart1, (uint8_t *)cal_msg, (uint16_t)cal_len, 100);
      }
    }
    else
    {
      HAL_UART_Transmit(&huart1, (uint8_t *)"[MPU9250] WARN: Gyro Calib noisy, fallback zero bias!\r\n", 55, 100);
    }

    /* Reset Fusion filter state so cold-start seeds cleanly on first balance cycle */
    Fusion_Reset();
  }
  else
  {
    /* Turn OFF LED PC13 to indicate failure */
    HAL_GPIO_WritePin(LED_GPIO_Port, LED_Pin, GPIO_PIN_SET);
    HAL_UART_Transmit(&huart1, (uint8_t *)"[MPU9250] ERROR: Sensor not found! Check PB6(SCL)/PB7(SDA).\r\n", 62, 100);
  }

  /* Initialize Cascaded Double-Loop PID Balance Controller */
  BalanceController_Init(&g_balance_ctrl);

  /* Create FreeRTOS Realtime Tasks with expanded stack frames (MISRA C & Safety-Critical) */
  if (xTaskCreate(StartBalanceTask, "BalanceTask", 512, NULL, tskIDLE_PRIORITY + 3, NULL) != pdPASS)
  {
    Error_Handler();
  }
  if (xTaskCreate(StartTelemetryTask, "TelemetryTask", 384, NULL, tskIDLE_PRIORITY + 1, NULL) != pdPASS)
  {
    Error_Handler();
  }

  /* Start FreeRTOS Multitasking Scheduler */
  vTaskStartScheduler();
  /* USER CODE END 2 */

  /* Infinite loop */
  /* USER CODE BEGIN WHILE */
  while (1)
  {
    /* USER CODE END WHILE */

    /* USER CODE BEGIN 3 */
  }
  /* USER CODE END 3 */
}

/**
  * @brief System Clock Configuration
  * @retval None
  */
void SystemClock_Config(void)
{
  RCC_OscInitTypeDef RCC_OscInitStruct = {0};
  RCC_ClkInitTypeDef RCC_ClkInitStruct = {0};

  /** Initializes the RCC Oscillators according to the specified parameters
  * in the RCC_OscInitTypeDef structure.
  */
  RCC_OscInitStruct.OscillatorType = RCC_OSCILLATORTYPE_HSE;
  RCC_OscInitStruct.HSEState = RCC_HSE_ON;
  RCC_OscInitStruct.HSEPredivValue = RCC_HSE_PREDIV_DIV1;
  RCC_OscInitStruct.HSIState = RCC_HSI_ON;
  RCC_OscInitStruct.PLL.PLLState = RCC_PLL_ON;
  RCC_OscInitStruct.PLL.PLLSource = RCC_PLLSOURCE_HSE;
  RCC_OscInitStruct.PLL.PLLMUL = RCC_PLL_MUL9;
  if (HAL_RCC_OscConfig(&RCC_OscInitStruct) != HAL_OK)
  {
    Error_Handler();
  }

  /** Initializes the CPU, AHB and APB buses clocks
  */
  RCC_ClkInitStruct.ClockType = RCC_CLOCKTYPE_HCLK|RCC_CLOCKTYPE_SYSCLK
                              |RCC_CLOCKTYPE_PCLK1|RCC_CLOCKTYPE_PCLK2;
  RCC_ClkInitStruct.SYSCLKSource = RCC_SYSCLKSOURCE_PLLCLK;
  RCC_ClkInitStruct.AHBCLKDivider = RCC_SYSCLK_DIV1;
  RCC_ClkInitStruct.APB1CLKDivider = RCC_HCLK_DIV2;
  RCC_ClkInitStruct.APB2CLKDivider = RCC_HCLK_DIV1;

  if (HAL_RCC_ClockConfig(&RCC_ClkInitStruct, FLASH_LATENCY_2) != HAL_OK)
  {
    Error_Handler();
  }

  /* Update CMSIS SystemCoreClock variable to match 72MHz PLL (ST Community Guideline) */
  SystemCoreClockUpdate();
}

/**
  * @brief USART1 Initialization Function
  * @param None
  * @retval None
  */
static void MX_USART1_UART_Init(void)
{

  /* USER CODE BEGIN USART1_Init 0 */

  /* USER CODE END USART1_Init 0 */

  /* USER CODE BEGIN USART1_Init 1 */

  /* USER CODE END USART1_Init 1 */
  huart1.Instance = USART1;
  huart1.Init.BaudRate = 115200;
  huart1.Init.WordLength = UART_WORDLENGTH_8B;
  huart1.Init.StopBits = UART_STOPBITS_1;
  huart1.Init.Parity = UART_PARITY_NONE;
  huart1.Init.Mode = UART_MODE_TX_RX;
  huart1.Init.HwFlowCtl = UART_HWCONTROL_NONE;
  huart1.Init.OverSampling = UART_OVERSAMPLING_16;
  if (HAL_UART_Init(&huart1) != HAL_OK)
  {
    Error_Handler();
  }
  /* USER CODE BEGIN USART1_Init 2 */

  /* USER CODE END USART1_Init 2 */

}

/**
  * @brief I2C1 Initialization Function
  * @param None
  * @retval None
  */
static void MX_I2C1_Init(void)
{
  hi2c1.Instance = I2C1;
  hi2c1.Init.ClockSpeed = 400000; /* Fast Mode 400kHz: Reduces I2C read time from 1.6ms to 0.4ms */
  hi2c1.Init.DutyCycle = I2C_DUTYCYCLE_2;
  hi2c1.Init.OwnAddress1 = 0;
  hi2c1.Init.AddressingMode = I2C_ADDRESSINGMODE_7BIT;
  hi2c1.Init.DualAddressMode = I2C_DUALADDRESS_DISABLE;
  hi2c1.Init.OwnAddress2 = 0;
  hi2c1.Init.GeneralCallMode = I2C_GENERALCALL_DISABLE;
  hi2c1.Init.NoStretchMode = I2C_NOSTRETCH_DISABLE;
  if (HAL_I2C_Init(&hi2c1) != HAL_OK)
  {
    Error_Handler();
  }
}

/**
  * @brief GPIO Initialization Function
  * @param None
  * @retval None
  */
static void MX_GPIO_Init(void)
{
  GPIO_InitTypeDef GPIO_InitStruct = {0};
/* USER CODE BEGIN MX_GPIO_Init_1 */
/* USER CODE END MX_GPIO_Init_1 */

  /* GPIO Ports Clock Enable */
  __HAL_RCC_GPIOC_CLK_ENABLE();
  __HAL_RCC_GPIOD_CLK_ENABLE();
  __HAL_RCC_GPIOA_CLK_ENABLE();
  __HAL_RCC_GPIOB_CLK_ENABLE();
  __HAL_RCC_AFIO_CLK_ENABLE();

  /* Configure GPIO pin Output Level: Default LED OFF (Active-LOW -> SET = OFF) */
  HAL_GPIO_WritePin(LED_GPIO_Port, LED_Pin, GPIO_PIN_SET);

  /*Configure GPIO pin : LED_Pin */
  GPIO_InitStruct.Pin = LED_Pin;
  GPIO_InitStruct.Mode = GPIO_MODE_OUTPUT_PP;
  GPIO_InitStruct.Pull = GPIO_NOPULL;
  GPIO_InitStruct.Speed = GPIO_SPEED_FREQ_LOW;
  HAL_GPIO_Init(LED_GPIO_Port, &GPIO_InitStruct);

/* USER CODE BEGIN MX_GPIO_Init_2 */
/* USER CODE END MX_GPIO_Init_2 */
}

/* USER CODE BEGIN 4 */
/**
  * @brief TIM2 Initialization Function (Encoder Interface for Left Motor: PA0 - CH1, PA1 - CH2)
  *        Resolution: 11 PPR * 30 Gear Ratio * 4 (TI12 Mode) = 1320 CPR
  * @param None
  * @retval None
  */
static void MX_TIM2_Init(void)
{
  TIM_Encoder_InitTypeDef sConfig = {0};
  TIM_MasterConfigTypeDef sMasterConfig = {0};

  htim2.Instance = TIM2;
  htim2.Init.Prescaler = 0;
  htim2.Init.CounterMode = TIM_COUNTERMODE_UP;
  htim2.Init.Period = 65535;
  htim2.Init.ClockDivision = TIM_CLOCKDIVISION_DIV1;
  htim2.Init.AutoReloadPreload = TIM_AUTORELOAD_PRELOAD_DISABLE;

  sConfig.EncoderMode = TIM_ENCODERMODE_TI12;
  sConfig.IC1Polarity = TIM_ICPOLARITY_RISING;
  sConfig.IC1Selection = TIM_ICSELECTION_DIRECTTI;
  sConfig.IC1Prescaler = TIM_ICPSC_DIV1;
  sConfig.IC1Filter = 6;
  sConfig.IC2Polarity = TIM_ICPOLARITY_RISING;
  sConfig.IC2Selection = TIM_ICSELECTION_DIRECTTI;
  sConfig.IC2Prescaler = TIM_ICPSC_DIV1;
  sConfig.IC2Filter = 6;

  if (HAL_TIM_Encoder_Init(&htim2, &sConfig) != HAL_OK)
  {
    Error_Handler();
  }
  sMasterConfig.MasterOutputTrigger = TIM_TRGO_RESET;
  sMasterConfig.MasterSlaveMode = TIM_MASTERSLAVEMODE_DISABLE;
  if (HAL_TIMEx_MasterConfigSynchronization(&htim2, &sMasterConfig) != HAL_OK)
  {
    Error_Handler();
  }
}

/**
  * @brief TIM3 Initialization Function (Encoder Interface for Right Motor: PA6 - CH1, PA7 - CH2)
  *        Resolution: 11 PPR * 30 Gear Ratio * 4 (TI12 Mode) = 1320 CPR
  * @param None
  * @retval None
  */
static void MX_TIM3_Init(void)
{
  TIM_Encoder_InitTypeDef sConfig = {0};
  TIM_MasterConfigTypeDef sMasterConfig = {0};

  htim3.Instance = TIM3;
  htim3.Init.Prescaler = 0;
  htim3.Init.CounterMode = TIM_COUNTERMODE_UP;
  htim3.Init.Period = 65535;
  htim3.Init.ClockDivision = TIM_CLOCKDIVISION_DIV1;
  htim3.Init.AutoReloadPreload = TIM_AUTORELOAD_PRELOAD_DISABLE;

  sConfig.EncoderMode = TIM_ENCODERMODE_TI12;
  sConfig.IC1Polarity = TIM_ICPOLARITY_RISING;
  sConfig.IC1Selection = TIM_ICSELECTION_DIRECTTI;
  sConfig.IC1Prescaler = TIM_ICPSC_DIV1;
  sConfig.IC1Filter = 6;
  sConfig.IC2Polarity = TIM_ICPOLARITY_RISING;
  sConfig.IC2Selection = TIM_ICSELECTION_DIRECTTI;
  sConfig.IC2Prescaler = TIM_ICPSC_DIV1;
  sConfig.IC2Filter = 6;

  if (HAL_TIM_Encoder_Init(&htim3, &sConfig) != HAL_OK)
  {
    Error_Handler();
  }
  sMasterConfig.MasterOutputTrigger = TIM_TRGO_RESET;
  sMasterConfig.MasterSlaveMode = TIM_MASTERSLAVEMODE_DISABLE;
  if (HAL_TIMEx_MasterConfigSynchronization(&htim3, &sMasterConfig) != HAL_OK)
  {
    Error_Handler();
  }
}

/**
  * @brief TIM4 Initialization Function (PWM for L298N: ENA - PB8, ENB - PB9)
  *        TIM4 Clock = 72MHz, PSC = 3, ARR = 999 -> PWM Frequency = 18kHz
  * @param None
  * @retval None
  */
static void MX_TIM4_Init(void)
{
  __HAL_RCC_TIM4_CLK_ENABLE();
  __HAL_RCC_GPIOB_CLK_ENABLE();
  TIM_ClockConfigTypeDef sClockSourceConfig = {0};
  TIM_MasterConfigTypeDef sMasterConfig = {0};
  TIM_OC_InitTypeDef sConfigOC = {0};

  htim4.Instance = TIM4;
  htim4.Init.Prescaler = 71;
  htim4.Init.CounterMode = TIM_COUNTERMODE_UP;
  htim4.Init.Period = 999;
  htim4.Init.ClockDivision = TIM_CLOCKDIVISION_DIV1;
  htim4.Init.AutoReloadPreload = TIM_AUTORELOAD_PRELOAD_ENABLE;
  if (HAL_TIM_Base_Init(&htim4) != HAL_OK)
  {
    Error_Handler();
  }
  sClockSourceConfig.ClockSource = TIM_CLOCKSOURCE_INTERNAL;
  if (HAL_TIM_ConfigClockSource(&htim4, &sClockSourceConfig) != HAL_OK)
  {
    Error_Handler();
  }
  if (HAL_TIM_PWM_Init(&htim4) != HAL_OK)
  {
    Error_Handler();
  }
  sMasterConfig.MasterOutputTrigger = TIM_TRGO_RESET;
  sMasterConfig.MasterSlaveMode = TIM_MASTERSLAVEMODE_DISABLE;
  if (HAL_TIMEx_MasterConfigSynchronization(&htim4, &sMasterConfig) != HAL_OK)
  {
    Error_Handler();
  }
  sConfigOC.OCMode = TIM_OCMODE_PWM1;
  sConfigOC.Pulse = 0;
  sConfigOC.OCPolarity = TIM_OCPOLARITY_HIGH;
  sConfigOC.OCFastMode = TIM_OCFAST_DISABLE;

  if (HAL_TIM_PWM_ConfigChannel(&htim4, &sConfigOC, TIM_CHANNEL_3) != HAL_OK)
  {
    Error_Handler();
  }
  if (HAL_TIM_PWM_ConfigChannel(&htim4, &sConfigOC, TIM_CHANNEL_4) != HAL_OK)
  {
    Error_Handler();
  }
}

static void Format_Float3(char *buf, size_t sz, float val)
{
  int32_t v = (int32_t)(val * 1000.0f);
  if (v < 0)
  {
    (void)snprintf(buf, sz, "-%ld.%03ld", (long)labs((long)(v / 1000)), (long)labs((long)(v % 1000)));
  }
  else
  {
    (void)snprintf(buf, sz, "%ld.%03ld", (long)(v / 1000), (long)(v % 1000));
  }
}

/**
  * @brief  Bộ giải mã số thực siêu nhẹ (Zero Library Overhead ~120 bytes Flash).
  *         Thay thế hoàn toàn strtof() để không kéo thư viện Newlib mprec/strtod cồng kềnh.
  */
static const char *Parse_Lightweight_Float(const char *str, float *out_val)
{
  if ((str == NULL) || (out_val == NULL))
  {
    return NULL;
  }

  while (*str == ' ')
  {
    str++;
  }

  bool is_negative = false;
  if (*str == '-')
  {
    is_negative = true;
    str++;
  }
  else if (*str == '+')
  {
    str++;
  }

  float integer_part = 0.0f;
  while ((*str >= '0') && (*str <= '9'))
  {
    integer_part = (integer_part * 10.0f) + (float)(*str - '0');
    str++;
  }

  float fraction_part = 0.0f;
  float divisor = 1.0f;
  if (*str == '.')
  {
    str++;
    while ((*str >= '0') && (*str <= '9'))
    {
      fraction_part = (fraction_part * 10.0f) + (float)(*str - '0');
      divisor *= 10.0f;
      str++;
    }
  }

  float result = integer_part + (fraction_part / divisor);
  *out_val = is_negative ? -result : result;
  return str;
}

static void Process_Dashboard_Command(const char *cmd)
{
  if (cmd == NULL)
  {
    return;
  }

  /* 1. Lệnh cấu hình PID vòng trong: $SET,IN,<kp>,<ki>,<kd> */
  if (strncmp(cmd, "$SET,IN,", 8) == 0)
  {
    const char *p = cmd + 8;
    float kp = 0.0f, ki = 0.0f, kd = 0.0f;
    p = Parse_Lightweight_Float(p, &kp);
    if ((p != NULL) && (*p == ','))
    {
      p = Parse_Lightweight_Float(p + 1, &ki);
      if ((p != NULL) && (*p == ','))
      {
        (void)Parse_Lightweight_Float(p + 1, &kd);

        /* Kẹp an toàn: Kp [0, 50], Ki [0, 20], Kd [0, 5] */
        if (kp < 0.0f) kp = 0.0f;
        if (kp > 50.0f) kp = 50.0f;
        if (ki < 0.0f) ki = 0.0f;
        if (ki > 20.0f) ki = 20.0f;
        if (kd < 0.0f) kd = 0.0f;
        if (kd > 5.0f) kd = 5.0f;

        BalanceController_SetInnerGains(&g_balance_ctrl, kp, ki, kd);

        char s_kp[16], s_ki[16], s_kd[16];
        Format_Float3(s_kp, sizeof(s_kp), kp);
        Format_Float3(s_ki, sizeof(s_ki), ki);
        Format_Float3(s_kd, sizeof(s_kd), kd);

        char ack[64];
        int len = snprintf(ack, sizeof(ack), "$ACK,IN,%s,%s,%s\r\n", s_kp, s_ki, s_kd);
        if (len > 0)
        {
          HAL_UART_Transmit(&huart1, (uint8_t *)ack, (uint16_t)len, 50);
        }
      }
    }
  }
  /* 2. Lệnh cấu hình PI vòng ngoài: $SET,OUT,<kp>,<ki> */
  else if (strncmp(cmd, "$SET,OUT,", 9) == 0)
  {
    const char *p = cmd + 9;
    float kp = 0.0f, ki = 0.0f;
    p = Parse_Lightweight_Float(p, &kp);
    if ((p != NULL) && (*p == ','))
    {
      (void)Parse_Lightweight_Float(p + 1, &ki);

      if (kp < 0.0f) kp = 0.0f;
      if (kp > 2.0f) kp = 2.0f;
      if (ki < 0.0f) ki = 0.0f;
      if (ki > 1.0f) ki = 1.0f;

      BalanceController_SetOuterGains(&g_balance_ctrl, kp, ki);

      char s_kp[16], s_ki[16];
      Format_Float3(s_kp, sizeof(s_kp), kp);
      Format_Float3(s_ki, sizeof(s_ki), ki);

      char ack[64];
      int len = snprintf(ack, sizeof(ack), "$ACK,OUT,%s,%s\r\n", s_kp, s_ki);
      if (len > 0)
      {
        HAL_UART_Transmit(&huart1, (uint8_t *)ack, (uint16_t)len, 50);
      }
    }
  }
  /* 3. Lệnh đặt điểm 0 cơ khí: $SET,ZERO,<offset> */
  else if (strncmp(cmd, "$SET,ZERO,", 10) == 0)
  {
    const char *p = cmd + 10;
    float offset = 0.0f;
    (void)Parse_Lightweight_Float(p, &offset);

    BalanceController_SetZeroOffset(&g_balance_ctrl, offset);

    char s_off[16];
    Format_Float3(s_off, sizeof(s_off), BalanceController_GetZeroOffset(&g_balance_ctrl));

    char ack[64];
    int len = snprintf(ack, sizeof(ack), "$ACK,ZERO,%s\r\n", s_off);
    if (len > 0)
    {
      HAL_UART_Transmit(&huart1, (uint8_t *)ack, (uint16_t)len, 50);
    }
  }
  /* 4. Lệnh reset tích phân: $CMD,RESET_I */
  else if (strncmp(cmd, "$CMD,RESET_I", 12) == 0)
  {
    BalanceController_ResetIntegrals(&g_balance_ctrl);
    HAL_UART_Transmit(&huart1, (uint8_t *)"$ACK,RESET_I\r\n", 14, 50);
  }
  /* 5. Lệnh truy vấn tham số hiện tại: $GET,PAR */
  else if (strncmp(cmd, "$GET,PAR", 8) == 0)
  {
    char s_kpin[16], s_kiin[16], s_kdin[16];
    char s_kpout[16], s_kiout[16], s_zoff[16];

    Format_Float3(s_kpin, sizeof(s_kpin), g_balance_ctrl.inner_params.Kp);
    Format_Float3(s_kiin, sizeof(s_kiin), g_balance_ctrl.inner_params.Ki);
    Format_Float3(s_kdin, sizeof(s_kdin), g_balance_ctrl.inner_params.Kd);
    Format_Float3(s_kpout, sizeof(s_kpout), g_balance_ctrl.outer_params.Kp);
    Format_Float3(s_kiout, sizeof(s_kiout), g_balance_ctrl.outer_params.Ki);
    Format_Float3(s_zoff, sizeof(s_zoff), BalanceController_GetZeroOffset(&g_balance_ctrl));

    char par_msg[128];
    int len = snprintf(par_msg, sizeof(par_msg),
                       "$PAR,%s,%s,%s,%s,%s,%s\r\n",
                       s_kpin, s_kiin, s_kdin, s_kpout, s_kiout, s_zoff);
    if (len > 0)
    {
      HAL_UART_Transmit(&huart1, (uint8_t *)par_msg, (uint16_t)len, 50);
    }
  }
}

void HAL_UART_RxCpltCallback(UART_HandleTypeDef *huart)
{
  if (huart->Instance == USART1)
  {
    uint8_t const ch = s_rx_char;

    /* 1. Lệnh điều khiển 1 byte trực tiếp (tiến, lùi, dừng, rẽ) - Độ trễ cực thấp */
    if ((s_uart_rx_idx == 0U) && (ch == 'F' || ch == 'f'))
    {
      g_robot_cmd = ROBOT_CMD_FORWARD;
      BalanceController_SetTargetSpeed(&g_balance_ctrl, 25.0f);
      BalanceController_SetTurnPwm(&g_balance_ctrl, 0.0f);
      HAL_GPIO_WritePin(LED_GPIO_Port, LED_Pin, GPIO_PIN_RESET);
    }
    else if ((s_uart_rx_idx == 0U) && (ch == 'B' || ch == 'b'))
    {
      g_robot_cmd = ROBOT_CMD_BACKWARD;
      BalanceController_SetTargetSpeed(&g_balance_ctrl, -25.0f);
      BalanceController_SetTurnPwm(&g_balance_ctrl, 0.0f);
      HAL_GPIO_WritePin(LED_GPIO_Port, LED_Pin, GPIO_PIN_RESET);
    }
    else if ((s_uart_rx_idx == 0U) && (ch == 'L' || ch == 'l'))
    {
      g_robot_cmd = ROBOT_CMD_LEFT;
      BalanceController_SetTurnPwm(&g_balance_ctrl, -35.0f);
    }
    else if ((s_uart_rx_idx == 0U) && (ch == 'R' || ch == 'r'))
    {
      g_robot_cmd = ROBOT_CMD_RIGHT;
      BalanceController_SetTurnPwm(&g_balance_ctrl, 35.0f);
    }
    else if ((s_uart_rx_idx == 0U) && (ch == 'S' || ch == 's'))
    {
      g_robot_cmd = ROBOT_CMD_STOP;
      BalanceController_SetTargetSpeed(&g_balance_ctrl, 0.0f);
      BalanceController_SetTurnPwm(&g_balance_ctrl, 0.0f);
      HAL_GPIO_WritePin(LED_GPIO_Port, LED_Pin, GPIO_PIN_SET);
    }
    else if ((s_uart_rx_idx == 0U) && (ch == 'O' || ch == 'o'))
    {
      /* Toggle cờ Bật/Tắt SimpleFOC LPF Encoder trực tiếp trong lúc xe đang chạy */
      bool const is_on = Encoder_LPF_IsEnabled(ENCODER_LEFT);
      Encoder_LPF_SetEnabledAll(!is_on);
      if (!is_on)
      {
        HAL_UART_Transmit(&huart1, (uint8_t *)"[LPF] SimpleFOC ENABLED (25Hz / Tf=6.4ms)\r\n", 43, 20);
      }
      else
      {
        HAL_UART_Transmit(&huart1, (uint8_t *)"[LPF] DISABLED (Raw Fast Response)\r\n", 36, 20);
      }
    }
    else
    {
      /* 2. Nhận gói chuỗi cấu hình Tune PID hoặc Command kết thúc bằng \r hoặc \n */
      if ((ch == '\n') || (ch == '\r'))
      {
        if (s_uart_rx_idx > 0U)
        {
          s_uart_rx_buf[s_uart_rx_idx] = '\0';
          if (!s_cmd_ready)
          {
            (void)memcpy(s_cmd_pending_buf, s_uart_rx_buf, (size_t)(s_uart_rx_idx + 1U));
            s_cmd_ready = true;
          }
          s_uart_rx_idx = 0U;
        }
      }
      else
      {
        if (s_uart_rx_idx < (UART_RX_BUFFER_SIZE - 1U))
        {
          s_uart_rx_buf[s_uart_rx_idx] = (char)ch;
          s_uart_rx_idx++;
        }
        else
        {
          /* Chống tràn buffer: reset lại chỉ số để bảo đảm an toàn Zero-Hang */
          s_uart_rx_idx = 0U;
        }
      }
    }

    /* Tiếp tục kích hoạt nhận ký tự tiếp theo */
    HAL_UART_Receive_IT(&huart1, &s_rx_char, 1);
  }
}

/**
  * @brief  UART Error Callback: Phục hồi ngắt khi gặp lỗi đường truyền (Overrun, Framing, Noise).
  *         Bảo đảm UART RX không bị treo (Zero-Hang) khi ESP32 khởi động lại hoặc có xung nhiễu.
  * @param  huart: con trỏ UART_HandleTypeDef
  * @retval None
  */
/**
  * @brief  I2C Memory Read DMA Completed Callback.
  * @param  hi2c: Pointer to I2C_HandleTypeDef
  * @retval None
  */
/**
  * @brief  Initialize Cortex-M3 DWT Cycle Counter (CYCCNT) for precise microsecond profiling.
  * @retval None
  */
/**
  * @brief  Read current 32-bit Cortex-M3 DWT cycle count.
  * @retval uint32_t: Current clock cycle counter
  */
static inline uint32_t DWT_GetCycles(void)
{
  return DWT->CYCCNT;
}

/**
  * @brief  Initialize Cortex-M3 DWT Cycle Counter (CYCCNT) for precise microsecond profiling.
  *         Strictly follows ARMv7-M & ST Community guidelines:
  *         1. Ensure SystemCoreClock is updated from hardware registers.
  *         2. Enable TRCENA in CoreDebug->DEMCR.
  *         3. Reset CYCCNT to 0.
  *         4. Enable CYCCNTENA in DWT->CTRL.
  *         5. Validate that the counter is incrementing.
  * @retval HAL_StatusTypeDef: HAL_OK if running, HAL_ERROR if DWT is not ticking
  */
static HAL_StatusTypeDef DWT_Init(void)
{
  /* Ensure SystemCoreClock matches real PLL frequency (72MHz) */
  SystemCoreClockUpdate();

  /* 1. Enable Global Trace and Debug block */
  CoreDebug->DEMCR |= CoreDebug_DEMCR_TRCENA_Msk;

  /* 2. Reset the Cycle Counter */
  DWT->CYCCNT = 0U;

  /* 3. Enable DWT Cycle Counter */
  DWT->CTRL |= DWT_CTRL_CYCCNTENA_Msk;

  /* 4. Self-test: Verify that DWT CYCCNT is actively incrementing */
  __NOP();
  __NOP();
  __NOP();
  if (DWT->CYCCNT == 0U)
  {
    return HAL_ERROR;
  }

  s_last_cyccnt = DWT->CYCCNT;
  return HAL_OK;
}

/**
  * @brief TIM1 Initialization Function (200Hz / 500Hz Periodic Hardware Control Loop)
  *        TIM1 Clock = 72MHz, PSC = 71 -> Counter Clock = 1MHz (1 tick = 1us)
  *        200Hz: ARR = 4999 (5000us = 5ms)
  *        500Hz: ARR = 1999 (2000us = 2ms)
  * @retval None
  */
static void MX_TIM1_Init(void)
{
  TIM_ClockConfigTypeDef sClockSourceConfig = {0};
  TIM_MasterConfigTypeDef sMasterConfig = {0};

  htim1.Instance = TIM1;
  htim1.Init.Prescaler = 71;
  htim1.Init.CounterMode = TIM_COUNTERMODE_UP;
#if (CONTROL_LOOP_FREQ_HZ == 500U)
  htim1.Init.Period = 1999;
#else
  htim1.Init.Period = 4999;
#endif
  htim1.Init.ClockDivision = TIM_CLOCKDIVISION_DIV1;
  htim1.Init.RepetitionCounter = 0;
  htim1.Init.AutoReloadPreload = TIM_AUTORELOAD_PRELOAD_ENABLE;
  if (HAL_TIM_Base_Init(&htim1) != HAL_OK)
  {
    Error_Handler();
  }
  sClockSourceConfig.ClockSource = TIM_CLOCKSOURCE_INTERNAL;
  if (HAL_TIM_ConfigClockSource(&htim1, &sClockSourceConfig) != HAL_OK)
  {
    Error_Handler();
  }
  sMasterConfig.MasterOutputTrigger = TIM_TRGO_RESET;
  sMasterConfig.MasterSlaveMode = TIM_MASTERSLAVEMODE_DISABLE;
  if (HAL_TIMEx_MasterConfigSynchronization(&htim1, &sMasterConfig) != HAL_OK)
  {
    Error_Handler();
  }
}

/**
  * @brief  Period elapsed callback in non-blocking mode (Hardware Timer Update).
  *         Calculates exact microsecond dt and triggers non-blocking MPU DMA read.
  * @param  htim: Pointer to TIM_HandleTypeDef
  * @retval None
  */
void HAL_TIM_PeriodElapsedCallback(TIM_HandleTypeDef *htim)
{
  if (htim->Instance == TIM1)
  {
    /* Hardware Timer 1 periodic tick if needed (non-blocking, zero I2C access) */
  }
}

void HAL_I2C_MemRxCpltCallback(I2C_HandleTypeDef *hi2c)
{
  if (hi2c->Instance == I2C1)
  {
    MPU9250_DMA_RxCallback(&mpu9250);
  }
}

/**
  * @brief  I2C Error Callback: Re-sync and clear bus if hardware hang occurs.
  * @param  hi2c: Pointer to I2C_HandleTypeDef
  * @retval None
  */
void HAL_I2C_ErrorCallback(I2C_HandleTypeDef *hi2c)
{
  if (hi2c->Instance == I2C1)
  {
    hi2c->State = HAL_I2C_STATE_READY;
    hi2c->Lock  = HAL_UNLOCKED;
    mpu9250.dma_busy = false;
  }
}

#if (defined(MPU9250_USE_INT_PIN) && (MPU9250_USE_INT_PIN == 1))
/**
  * @brief  GPIO EXTI Callback for MPU-9250 INT Pin.
  * @param  GPIO_Pin: Specifies the pin connected to EXTI line
  * @retval None
  */
void HAL_GPIO_EXTI_Callback(uint16_t GPIO_Pin)
{
  if (GPIO_Pin == MPU9250_INT_PIN)
  {
    MPU9250_EXTI_Callback(&mpu9250);
  }
}
#endif

void HAL_UART_ErrorCallback(UART_HandleTypeDef *huart)
{
  if (huart->Instance == USART1)
  {
    __HAL_UART_CLEAR_OREFLAG(huart);
    __HAL_UART_CLEAR_NEFLAG(huart);
    __HAL_UART_CLEAR_FEFLAG(huart);
    __HAL_UART_CLEAR_PEFLAG(huart);
    s_uart_rx_idx = 0U;
    HAL_UART_Receive_IT(&huart1, &s_rx_char, 1);
  }
}

/**
  * @brief Balance Task: Realtime Control Loop (10ms = 100Hz).
  *        Dành riêng cho vòng lặp cân bằng: Đọc IMU & tính PID.
  * @param argument: Not used
  */
/**
  * @brief Balance Task: Realtime Control Loop (5ms = 200Hz).
  *        Dành riêng cho vòng lặp cân bằng: Đọc IMU & tính PID kép Cascaded.
  * @param argument: Not used
  */
static void StartBalanceTask(void *argument)
{
  (void)argument;
  TickType_t xLastWakeTime = xTaskGetTickCount();
  const TickType_t xFrequency = pdMS_TO_TICKS(5); /* 5ms = 200Hz deterministic rate */

  for (;;)
  {
    vTaskDelayUntil(&xLastWakeTime, xFrequency);

    /* 1. Calculate actual dt using DWT CYCCNT with sub-microsecond precision */
    uint32_t current_cyccnt = DWT->CYCCNT;
    uint32_t delta_cycles = current_cyccnt - s_last_cyccnt;
    s_last_cyccnt = current_cyccnt;

    uint32_t cpu_freq = (SystemCoreClock > 0U) ? SystemCoreClock : 72000000U;
    g_dt_sec = (float)delta_cycles / (float)cpu_freq;
    if ((g_dt_sec <= 0.0001f) || (g_dt_sec > 0.05f))
    {
      g_dt_sec = 0.005f; /* 5ms fallback */
    }

    /* 2. Update Wheel Encoders using measured dt */
    Encoder_UpdateAll(g_dt_sec);

    if (mpu9250.is_initialized)
    {
      /* 3. Read sensor in Task Context (safe, non-blocking to other tasks) */
      if (MPU9250_ReadSensors(&mpu9250) == MPU9250_STATUS_OK)
      {
        /* Package sensor data into vector_t for Fusion processing */
        vector_t acc = {
            .x = mpu9250.accel_g[0],
            .y = mpu9250.accel_g[1],
            .z = mpu9250.accel_g[2]
        };
        vector_t gyr = {
            .x = mpu9250.gyro_dps[0],
            .y = mpu9250.gyro_dps[1],
            .z = mpu9250.gyro_dps[2]
        };
        vector_t mag = {
            .x = 0.0f,
            .y = 0.0f,
            .z = 0.0f
        };

        /* Compute filtered orientation angles via Fusion filter */
        vector_t angles = process_imu_angles(acc, gyr, mag, (double)g_dt_sec);

#if (defined(FUSION_BALANCE_AXIS_PITCH_Y) && (FUSION_BALANCE_AXIS_PITCH_Y == 1U))
        float pitch_angle = angles.y;
        float gyro_rate   = mpu9250.gyro_dps[1];
#else
        float pitch_angle = angles.x;
        float gyro_rate   = mpu9250.gyro_dps[0];
#endif

        /* Sync back to mpu9250 struct for telemetry and monitor consistency */
        mpu9250.pitch_filtered  = pitch_angle;
        mpu9250.gyro_pitch_rate = gyro_rate;

        float speed_l     = Encoder_GetRPM(ENCODER_LEFT);
        float speed_r     = Encoder_GetRPM(ENCODER_RIGHT);

        /* 4. Execute Cascaded Double-Loop PID Control Step */
        BalanceController_Step(&g_balance_ctrl,
                               pitch_angle,
                               gyro_rate,
                               speed_l,
                               speed_r,
                               g_dt_sec);

        /* 5. Actuate Dual L298N Motors */
        g_current_pwm_l = g_balance_ctrl.state.motor_cmd_left;
        g_current_pwm_r = g_balance_ctrl.state.motor_cmd_right;
        Motor_SetSpeedBoth(g_current_pwm_l, g_current_pwm_r);
      }
      else
      {
        Motor_SetSpeedBoth(0, 0);
      }
    }
    else
    {
      Motor_SetSpeedBoth(0, 0);
    }
  }
}

/**
  * @brief Telemetry Task (50ms = 20Hz).
  *        Định dạng chuỗi CSV chuẩn hóa ($PID) phục vụ Tune PID và Dashboard.
  * @param argument: Not used
  */
static void StartTelemetryTask(void *argument)
{
  (void)argument;
  TickType_t xLastWakeTime = xTaskGetTickCount();
  const TickType_t xFrequency = pdMS_TO_TICKS(50);
  uint8_t heartbeat_cnt = 0U;

  for (;;)
  {
    vTaskDelayUntil(&xLastWakeTime, xFrequency);

    /* Xử lý lệnh điều khiển & Tune PID từ Dashboard nếu có */
    if (s_cmd_ready)
    {
      Process_Dashboard_Command(s_cmd_pending_buf);
      s_cmd_ready = false;
    }

    heartbeat_cnt++;
    if (mpu9250.is_initialized)
    {
      /* Heartbeat: Nhấp nháy 1Hz (500ms ON / 500ms OFF) báo hiệu STM32 sống khỏe */
      if (heartbeat_cnt >= 10U)
      {
        HAL_GPIO_TogglePin(LED_GPIO_Port, LED_Pin);
        heartbeat_cnt = 0U;
      }

      uint32_t now_ms = (uint32_t)(xTaskGetTickCount() * portTICK_PERIOD_MS);
      char cmd_c = 'S';
      if (g_robot_cmd == ROBOT_CMD_FORWARD)
      {
        cmd_c = 'F';
      }
      else if (g_robot_cmd == ROBOT_CMD_BACKWARD)
      {
        cmd_c = 'B';
      }
      else if (g_robot_cmd == ROBOT_CMD_LEFT)
      {
        cmd_c = 'L';
      }
      else if (g_robot_cmd == ROBOT_CMD_RIGHT)
      {
        cmd_c = 'R';
      }

      int32_t pitch_cdeg  = (int32_t)(g_balance_ctrl.state.pitch_angle * 100.0f);
      int32_t target_cdeg = (int32_t)(g_balance_ctrl.state.pitch_target * 100.0f);
      int32_t gyro_tenth  = (int32_t)(g_balance_ctrl.state.gyro_pitch_rate * 10.0f);
      int32_t speed_l     = (int32_t)(Encoder_GetRPM(ENCODER_LEFT) * 10.0f);
      int32_t speed_r     = (int32_t)(Encoder_GetRPM(ENCODER_RIGHT) * 10.0f);
      int16_t pwm_l       = (int16_t)g_balance_ctrl.state.motor_cmd_left;
      int16_t pwm_r       = (int16_t)g_balance_ctrl.state.motor_cmd_right;
      uint8_t is_safe     = g_balance_ctrl.state.is_emergency_stop ? 0U : 1U;

      /* Chuẩn hóa định dạng $PID tương thích 100% với dashboard.py và CSV Log:
       * Cột: Time_ms, Pitch, Target, Safe, GyroRate, PWM_L, PWM_R, RPM_L, RPM_R, Cmd
       */
      char telem[160];
      int len = snprintf(telem, sizeof(telem),
                         "$PID,%lu,%ld.%02ld,%ld.%02ld,%u,%ld.%01ld,%d,%d,%ld.%01ld,%ld.%01ld,%c\r\n",
                         (unsigned long)now_ms,
                         (long)(pitch_cdeg / 100), (long)labs((long)(pitch_cdeg % 100)),
                         (long)(target_cdeg / 100), (long)labs((long)(target_cdeg % 100)),
                         (unsigned int)is_safe,
                         (long)(gyro_tenth / 10), (long)labs((long)(gyro_tenth % 10)),
                         (int)pwm_l, (int)pwm_r,
                         (long)(speed_l / 10), (long)labs((long)(speed_l % 10)),
                         (long)(speed_r / 10), (long)labs((long)(speed_r % 10)),
                         cmd_c);
      if (len > 0)
      {
        HAL_UART_Transmit(&huart1, (uint8_t *)telem, (uint16_t)len, 20);
      }

      /* Diagnostic accelerometer packet; keep the existing $PID layout intact.
       * $ACC,Time_ms,Ax_g,Ay_g,Az_g,Pitch_accel_deg
       * Ax/Ay/Az use the same sensor axes as the Fusion input, after MPU DLPF.
       */
      float ax, ay, az;
      taskENTER_CRITICAL();
      ax = mpu9250.accel_g[0];
      ay = mpu9250.accel_g[1];
      az = mpu9250.accel_g[2];
      taskEXIT_CRITICAL();
#if (defined(FUSION_BALANCE_AXIS_PITCH_Y) && (FUSION_BALANCE_AXIS_PITCH_Y == 1U))
      float accel_pitch = atan2f(-ax, sqrtf(ay * ay + az * az)) * RAD_TO_DEG;
#else
      float accel_pitch = atan2f(ay, az) * RAD_TO_DEG;
#endif
      char ax_text[16], ay_text[16], az_text[16], pitch_text[16];
      Format_Float3(ax_text, sizeof(ax_text), ax);
      Format_Float3(ay_text, sizeof(ay_text), ay);
      Format_Float3(az_text, sizeof(az_text), az);
      Format_Float3(pitch_text, sizeof(pitch_text), accel_pitch);
      len = snprintf(telem, sizeof(telem), "$ACC,%lu,%s,%s,%s,%s\r\n",
                     (unsigned long)now_ms, ax_text, ay_text, az_text, pitch_text);
      if ((len > 0) && ((size_t)len < sizeof(telem)))
      {
        HAL_UART_Transmit(&huart1, (uint8_t *)telem, (uint16_t)len, 20);
      }
    }
    else
    {
      /* Cảnh báo MPU offline: Nhấp nháy LED nhanh 5Hz (100ms) */
      if (heartbeat_cnt >= 2U)
      {
        HAL_GPIO_TogglePin(LED_GPIO_Port, LED_Pin);
        heartbeat_cnt = 0U;
      }
      HAL_UART_Transmit(&huart1, (uint8_t *)"$PID,0,0.00,0.00,0,0.0,0,0,0.0,0.0,E\r\n", 39, 20);
    }
  }
}
/* USER CODE END 4 */

/**
  * @brief  This function is executed in case of error occurrence.
  * @retval None
  */
void Error_Handler(void)
{
  /* USER CODE BEGIN Error_Handler_Debug */
  HAL_UART_Transmit(&huart1, (uint8_t *)"[FATAL] System trapped in Error_Handler!\r\n", 42, 100);
  while (1)
  {
    HAL_GPIO_TogglePin(LED_GPIO_Port, LED_Pin);
    for (volatile uint32_t d = 0; d < 200000U; d++)
    {
      __NOP();
    }
  }
  /* USER CODE END Error_Handler_Debug */
}

#ifdef  USE_FULL_ASSERT
/**
  * @brief  Reports the name of the source file and the source line number
  *         where the assert_param error has occurred.
  * @param  file: pointer to the source file name
  * @param  line: assert_param error line source number
  * @retval None
  */
void assert_failed(uint8_t *file, uint32_t line)
{
  /* USER CODE BEGIN 6 */
  /* User can add his own implementation to report the file name and line number,
     ex: printf("Wrong parameters value: file %s on line %d\r\n", file, line) */
  /* USER CODE END 6 */
}
#endif /* USE_FULL_ASSERT */
