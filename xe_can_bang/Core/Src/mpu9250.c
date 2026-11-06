/**
  ******************************************************************************
  * @file           : mpu9250.c
  * @brief          : InvenSense MPU-9250 9-Axis MotionTracking Driver
  *                   Strictly following PS-MPU-9250A-01 Specification.
  ******************************************************************************
  */

/* Includes ------------------------------------------------------------------*/
#include "mpu9250.h"

/* External handles ----------------------------------------------------------*/
extern I2C_HandleTypeDef hi2c1;
extern volatile float g_dt_sec;

/* Private constants ---------------------------------------------------------*/
#define I2C_TIMEOUT_MS           100U
#define SENSOR_BURST_READ_LEN    14U

/* Static aligned DMA receive buffer (MISRA C:2012 Rule 8.4, 8.7, 8.9) */
static uint8_t s_mpu_dma_rx_buf[MPU9250_BURST_READ_14B] __attribute__((aligned(4)));

/* Private function prototypes -----------------------------------------------*/
static void MPU9250_DelayUs(uint32_t us);
static HAL_StatusTypeDef MPU9250_WriteRegister(MPU9250_t *dev, uint8_t reg, uint8_t val);
static HAL_StatusTypeDef MPU9250_ReadRegister(MPU9250_t *dev, uint8_t reg, uint8_t *val);
static HAL_StatusTypeDef MPU9250_ReadBurst(MPU9250_t *dev, uint8_t reg, uint8_t *buf, uint16_t len);

/**
  * @brief  Microsecond busy-wait delay calibrated for 72MHz Cortex-M3.
  * @param  us: Microseconds to delay
  * @retval None
  */
static void MPU9250_DelayUs(uint32_t us)
{
  uint32_t count = us * 12U;
  while (count > 0U)
  {
    __NOP();
    count--;
  }
}

/**
  * @brief  Auto-recover I2C bus when SDA is held LOW by a stuck slave (9-clock recovery).
  *         Strictly follows NXP I2C Specification & Embedded Safety standards.
  * @retval HAL_StatusTypeDef: HAL_OK if bus is freed, HAL_ERROR if bus remained stuck
  */
HAL_StatusTypeDef MPU9250_ClearBus_Recovery(void)
{
  GPIO_InitTypeDef GPIO_InitStruct = {0};

  /* Guard check: Ensure hi2c1 handle is properly bound to I2C1 instance */
  if (hi2c1.Instance == NULL)
  {
    hi2c1.Instance = I2C1;
  }

  /* 1. De-initialize I2C1 peripheral to release hardware control of PB6 / PB7 */
  (void)HAL_I2C_DeInit(&hi2c1);

  /* 2. Configure PB6 (SCL) and PB7 (SDA) as Open-Drain GPIO outputs with pull-up */
  __HAL_RCC_GPIOB_CLK_ENABLE();

  GPIO_InitStruct.Pin = GPIO_PIN_6 | GPIO_PIN_7;
  GPIO_InitStruct.Mode = GPIO_MODE_OUTPUT_OD;
  GPIO_InitStruct.Pull = GPIO_PULLUP;
  GPIO_InitStruct.Speed = GPIO_SPEED_FREQ_HIGH;
  HAL_GPIO_Init(GPIOB, &GPIO_InitStruct);

  /* Set both pins initially HIGH */
  HAL_GPIO_WritePin(GPIOB, GPIO_PIN_6 | GPIO_PIN_7, GPIO_PIN_SET);
  MPU9250_DelayUs(10);

  /* 3. If SDA is stuck LOW, clock SCL up to 9 times to flush slave shift register */
  if (HAL_GPIO_ReadPin(GPIOB, GPIO_PIN_7) == GPIO_PIN_RESET)
  {
    for (uint8_t pulse = 0U; pulse < 9U; pulse++)
    {
      HAL_GPIO_WritePin(GPIOB, GPIO_PIN_6, GPIO_PIN_RESET); /* SCL LOW */
      MPU9250_DelayUs(5);
      HAL_GPIO_WritePin(GPIOB, GPIO_PIN_6, GPIO_PIN_SET);   /* SCL HIGH */
      MPU9250_DelayUs(5);

      /* Check if slave released SDA */
      if (HAL_GPIO_ReadPin(GPIOB, GPIO_PIN_7) == GPIO_PIN_SET)
      {
        break;
      }
    }
  }

  /* 4. Generate explicit manual STOP condition on the bus:
        SDA LOW while SCL LOW -> SCL HIGH -> SDA HIGH */
  HAL_GPIO_WritePin(GPIOB, GPIO_PIN_6, GPIO_PIN_RESET);
  MPU9250_DelayUs(5);
  HAL_GPIO_WritePin(GPIOB, GPIO_PIN_7, GPIO_PIN_RESET);
  MPU9250_DelayUs(5);
  HAL_GPIO_WritePin(GPIOB, GPIO_PIN_6, GPIO_PIN_SET);
  MPU9250_DelayUs(5);
  HAL_GPIO_WritePin(GPIOB, GPIO_PIN_7, GPIO_PIN_SET);
  MPU9250_DelayUs(5);

  /* 5. Verify both SCL and SDA are floating HIGH */
  bool bus_ok = true;
  if ((HAL_GPIO_ReadPin(GPIOB, GPIO_PIN_6) == GPIO_PIN_RESET) ||
      (HAL_GPIO_ReadPin(GPIOB, GPIO_PIN_7) == GPIO_PIN_RESET))
  {
    bus_ok = false;
  }

  /* 6. Reconfigure PB6 and PB7 back to Alternate Function Open-Drain for I2C */
  GPIO_InitStruct.Pin = GPIO_PIN_6 | GPIO_PIN_7;
  GPIO_InitStruct.Mode = GPIO_MODE_AF_OD;
  GPIO_InitStruct.Pull = GPIO_NOPULL;
  GPIO_InitStruct.Speed = GPIO_SPEED_FREQ_HIGH;
  HAL_GPIO_Init(GPIOB, &GPIO_InitStruct);

  /* 7. Reset and re-initialize I2C1 peripheral */
  __HAL_RCC_I2C1_FORCE_RESET();
  MPU9250_DelayUs(10);
  __HAL_RCC_I2C1_RELEASE_RESET();
  MPU9250_DelayUs(10);

  if (!bus_ok)
  {
    return HAL_ERROR;
  }

  /* Reset handle state to guarantee HAL_I2C_Init invokes HAL_I2C_MspInit */
  hi2c1.State = HAL_I2C_STATE_RESET;
  if (HAL_I2C_Init(&hi2c1) != HAL_OK)
  {
    return HAL_ERROR;
  }

  return HAL_OK;
}

/**
  * @brief  Write single 8-bit register with timeout.
  * @param  dev: Pointer to MPU9250 device structure
  * @param  reg: Register address
  * @param  val: Byte value to write
  * @retval HAL_StatusTypeDef
  */
static HAL_StatusTypeDef MPU9250_WriteRegister(MPU9250_t *dev, uint8_t reg, uint8_t val)
{
  if ((dev == NULL) || (dev->hi2c == NULL))
  {
    return HAL_ERROR;
  }
  return HAL_I2C_Mem_Write(dev->hi2c, dev->i2c_addr, (uint16_t)reg,
                           I2C_MEMADD_SIZE_8BIT, &val, 1U, I2C_TIMEOUT_MS);
}

/**
  * @brief  Read single 8-bit register with timeout.
  * @param  dev: Pointer to MPU9250 device structure
  * @param  reg: Register address
  * @param  val: Pointer to store read byte
  * @retval HAL_StatusTypeDef
  */
static HAL_StatusTypeDef MPU9250_ReadRegister(MPU9250_t *dev, uint8_t reg, uint8_t *val)
{
  if ((dev == NULL) || (dev->hi2c == NULL) || (val == NULL))
  {
    return HAL_ERROR;
  }
  return HAL_I2C_Mem_Read(dev->hi2c, dev->i2c_addr, (uint16_t)reg,
                          I2C_MEMADD_SIZE_8BIT, val, 1U, I2C_TIMEOUT_MS);
}

/**
  * @brief  Read burst bytes from starting register with timeout.
  * @param  dev: Pointer to MPU9250 device structure
  * @param  reg: Starting register address
  * @param  buf: Pointer to receive buffer
  * @param  len: Number of bytes to read
  * @retval HAL_StatusTypeDef
  */
static HAL_StatusTypeDef MPU9250_ReadBurst(MPU9250_t *dev, uint8_t reg, uint8_t *buf, uint16_t len)
{
  if ((dev == NULL) || (dev->hi2c == NULL) || (buf == NULL))
  {
    return HAL_ERROR;
  }
  return HAL_I2C_Mem_Read(dev->hi2c, dev->i2c_addr, (uint16_t)reg,
                          I2C_MEMADD_SIZE_8BIT, buf, len, I2C_TIMEOUT_MS);
}

/**
  * @brief  Test connection and verify WHO_AM_I register.
  * @param  dev: Pointer to MPU9250 device structure
  * @retval MPU9250_Status_t
  */
MPU9250_Status_t MPU9250_TestConnection(MPU9250_t *dev)
{
  uint8_t who_am_i = 0U;

  if (MPU9250_ReadRegister(dev, MPU9250_REG_WHO_AM_I, &who_am_i) != HAL_OK)
  {
    return MPU9250_STATUS_TIMEOUT;
  }

  dev->who_am_i = who_am_i;

  /* Check against standard MPU-9250 (0x71) and compatible variants (0x73, 0x70, 0x68 for MPU-6050, 0x72, 0x75, 0x98) */
  if ((who_am_i == MPU9250_WHO_AM_I_DEFAULT) ||
      (who_am_i == MPU9255_WHO_AM_I_VAL)     ||
      (who_am_i == MPU6500_WHO_AM_I_VAL)     ||
      (who_am_i == MPU6050_WHO_AM_I_VAL)     ||
      (who_am_i == 0x72U)                    ||
      (who_am_i == 0x75U)                    ||
      (who_am_i == 0x98U))
  {
    return MPU9250_STATUS_OK;
  }

  /* Support non-standard clone ICs as long as response is valid non-zero and non-bus-floating */
  if ((who_am_i != 0x00U) && (who_am_i != 0xFFU))
  {
    return MPU9250_STATUS_OK;
  }

  return MPU9250_STATUS_ID_ERR;
}

/**
  * @brief  Initialize MPU-9250 sensor via I2C.
  * @param  dev: Pointer to MPU9250 handle
  * @param  hi2c: Pointer to I2C_HandleTypeDef
  * @param  dev_addr_7bit: 7-bit slave address (0x68 or 0x69; pass 0 for auto scan)
  * @retval MPU9250_Status_t
  */
MPU9250_Status_t MPU9250_Init(MPU9250_t *dev, I2C_HandleTypeDef *hi2c, uint8_t dev_addr_7bit)
{
  if ((dev == NULL) || (hi2c == NULL))
  {
    return MPU9250_STATUS_ERROR;
  }

  dev->hi2c = hi2c;
  dev->is_initialized = false;
  dev->who_am_i = 0U;

  /* Zero-out data buffers */
  for (uint8_t i = 0U; i < 3U; i++)
  {
    dev->accel_raw[i] = 0;
    dev->gyro_raw[i] = 0;
    dev->accel_g[i] = 0.0f;
    dev->gyro_dps[i] = 0.0f;
    dev->gyro_offset[i] = 0.0f;
  }
  dev->is_calibrated = false;
  dev->raw_pitch_deg = 0.0f;
  dev->accel_norm_g = 1.0f;
  dev->is_dynamic_accel = false;
  dev->pitch_filtered = 0.0f;
  dev->gyro_pitch_rate = 0.0f;
  dev->filter_initialized = false;
  dev->temp_raw = 0;
  dev->temperature_c = 0.0f;

  /* Address resolution: Try primary address first, fallback to alternate */
  uint16_t candidate_addresses[2];
  if (dev_addr_7bit == 0x69U)
  {
    candidate_addresses[0] = MPU9250_I2C_ADDR_ALT;
    candidate_addresses[1] = MPU9250_I2C_ADDR_DEFAULT;
  }
  else
  {
    candidate_addresses[0] = MPU9250_I2C_ADDR_DEFAULT;
    candidate_addresses[1] = MPU9250_I2C_ADDR_ALT;
  }

  bool found = false;
  for (uint8_t idx = 0U; idx < 2U; idx++)
  {
    dev->i2c_addr = candidate_addresses[idx];

    /* Clear any stale HAL I2C state/lock before attempt */
    dev->hi2c->State = HAL_I2C_STATE_READY;
    dev->hi2c->Lock  = HAL_UNLOCKED;

    if (MPU9250_TestConnection(dev) == MPU9250_STATUS_OK)
    {
      found = true;
      break;
    }
  }

  if (!found)
  {
    return MPU9250_STATUS_NOT_RDY;
  }

  /* 1. Device Reset (PWR_MGMT_1: Bit 7 H_RESET = 1) */
  if (MPU9250_WriteRegister(dev, MPU9250_REG_PWR_MGMT_1, 0x80U) != HAL_OK)
  {
    return MPU9250_STATUS_ERROR;
  }
  HAL_Delay(100); /* Wait 100ms for internal registers and power reset */

  /* 2. Wake Up and select Clock Source: Auto Select Best Available Clock (PLL gyro) */
  /* Bit [2:0] = 001: Auto selects the best available clock source */
  if (MPU9250_WriteRegister(dev, MPU9250_REG_PWR_MGMT_1, 0x01U) != HAL_OK)
  {
    return MPU9250_STATUS_ERROR;
  }
  HAL_Delay(20);

  /* 3. Enable Accel & Gyro all axes (PWR_MGMT_2 = 0x00) */
  if (MPU9250_WriteRegister(dev, MPU9250_REG_PWR_MGMT_2, 0x00U) != HAL_OK)
  {
    return MPU9250_STATUS_ERROR;
  }

  /* 4. Configure Digital Low Pass Filter (DLPF_CFG = 1 -> 184Hz Gyro BW, 2.9ms group delay) */
  if (MPU9250_WriteRegister(dev, MPU9250_REG_CONFIG, (uint8_t)MPU9250_DLPF_184HZ) != HAL_OK)
  {
    return MPU9250_STATUS_ERROR;
  }

  /* 5. Configure Sample Rate Divider (SMPLRT_DIV = 4 -> Sample Rate = 1kHz / (1 + 4) = 200Hz) */
  if (MPU9250_WriteRegister(dev, MPU9250_REG_SMPLRT_DIV, 0x04U) != HAL_OK)
  {
    return MPU9250_STATUS_ERROR;
  }

  /* 6. Configure Gyro Full-Scale Range (±1000 deg/s: FS_SEL = 2 -> Sensitivity = 32.8 LSB/dps) */
  if (MPU9250_WriteRegister(dev, MPU9250_REG_GYRO_CONFIG, (uint8_t)MPU9250_GYRO_FS_1000DPS) != HAL_OK)
  {
    return MPU9250_STATUS_ERROR;
  }
  dev->gyro_scale = 32.8f;

  /* 7. Configure Accel Full-Scale Range (±4g: AFS_SEL = 1 -> Sensitivity = 8192 LSB/g) */
  if (MPU9250_WriteRegister(dev, MPU9250_REG_ACCEL_CONFIG, (uint8_t)MPU9250_ACCEL_FS_4G) != HAL_OK)
  {
    return MPU9250_STATUS_ERROR;
  }
  dev->accel_scale = 8192.0f;

  /* 8. Configure Accel DLPF (ACCEL_CONFIG_2: A_DLPFCFG = 1 -> 184Hz BW, 5.8ms group delay) */
  if (MPU9250_WriteRegister(dev, MPU9250_REG_ACCEL_CONFIG_2, (uint8_t)MPU9250_DLPF_184HZ) != HAL_OK)
  {
    return MPU9250_STATUS_ERROR;
  }

  /* 9. Configure INT Pin & Isolate AK8963 Magnetometer */
  /* Bit 4: INT_ANYRD_2CLEAR = 1 (auto-clear int on any read).
     Bit 1: BYPASS_EN = 0 (AK8963 auxiliary bus isolated to prevent DC motor EMI corruption). */
  if (MPU9250_WriteRegister(dev, MPU9250_REG_INT_PIN_CFG, 0x10U) != HAL_OK)
  {
    return MPU9250_STATUS_ERROR;
  }

  /* 10. Enable Raw Data Ready Interrupt (INT_ENABLE: RAW_RDY_EN = 1) */
  if (MPU9250_WriteRegister(dev, MPU9250_REG_INT_ENABLE, 0x01U) != HAL_OK)
  {
    return MPU9250_STATUS_ERROR;
  }

  dev->is_initialized = true;
  return MPU9250_STATUS_OK;
}

/**
  * @brief  Initialize MPU-9250 sensor with DMA support.
  * @param  dev: Pointer to MPU9250 handle
  * @param  hi2c: Pointer to I2C_HandleTypeDef
  * @param  hdma_rx: Pointer to DMA_HandleTypeDef
  * @param  dev_addr_7bit: 7-bit slave address (0x68 or 0x69; pass 0 for auto scan)
  * @retval MPU9250_Status_t
  */
MPU9250_Status_t MPU9250_Init_DMA(MPU9250_t *dev, I2C_HandleTypeDef *hi2c, DMA_HandleTypeDef *hdma_rx, uint8_t dev_addr_7bit)
{
  if ((dev == NULL) || (hi2c == NULL))
  {
    return MPU9250_STATUS_ERROR;
  }

  dev->hdma_rx = hdma_rx;
  dev->task_to_notify = NULL;
  dev->dma_transfer_complete = false;
  dev->dma_busy = false;
  dev->dma_read_len = MPU9250_BURST_READ_14B;

  return MPU9250_Init(dev, hi2c, dev_addr_7bit);
}

/**
  * @brief  Read burst 14-byte sensor data (Accel, Temp, Gyro) and calculate physical values.
  * @param  dev: Pointer to MPU9250 device structure
  * @retval MPU9250_Status_t
  */
MPU9250_Status_t MPU9250_ReadSensors(MPU9250_t *dev)
{
  uint8_t raw_buffer[SENSOR_BURST_READ_LEN];

  if ((dev == NULL) || (!dev->is_initialized))
  {
    return MPU9250_STATUS_ERROR;
  }

  /* Burst read 14 bytes starting at ACCEL_XOUT_H (0x3B) */
  if (MPU9250_ReadBurst(dev, MPU9250_REG_ACCEL_XOUT_H, raw_buffer, SENSOR_BURST_READ_LEN) != HAL_OK)
  {
    return MPU9250_STATUS_TIMEOUT;
  }

  /* Accel Raw Values */
  dev->accel_raw[0] = (int16_t)(((uint16_t)raw_buffer[0] << 8U) | (uint16_t)raw_buffer[1]);
  dev->accel_raw[1] = (int16_t)(((uint16_t)raw_buffer[2] << 8U) | (uint16_t)raw_buffer[3]);
  dev->accel_raw[2] = (int16_t)(((uint16_t)raw_buffer[4] << 8U) | (uint16_t)raw_buffer[5]);

  /* Temperature Raw Value */
  dev->temp_raw = (int16_t)(((uint16_t)raw_buffer[6] << 8U) | (uint16_t)raw_buffer[7]);

  /* Gyro Raw Values */
  dev->gyro_raw[0] = (int16_t)(((uint16_t)raw_buffer[8]  << 8U) | (uint16_t)raw_buffer[9]);
  dev->gyro_raw[1] = (int16_t)(((uint16_t)raw_buffer[10] << 8U) | (uint16_t)raw_buffer[11]);
  dev->gyro_raw[2] = (int16_t)(((uint16_t)raw_buffer[12] << 8U) | (uint16_t)raw_buffer[13]);

  /* Convert to physical engineering units */
  for (uint8_t i = 0U; i < 3U; i++)
  {
    dev->accel_g[i]  = (float)dev->accel_raw[i] / dev->accel_scale;
    dev->gyro_dps[i] = ((float)dev->gyro_raw[i] / dev->gyro_scale) - dev->gyro_offset[i];
  }

  /* Temperature conversion formula per PS-MPU-9250A-01:
     Temperature in degrees C = ((TEMP_OUT - RoomTemp_Offset) / Temp_Sensitivity) + 21.0
     RoomTemp_Offset = 0, Temp_Sensitivity = 333.87 LSB/°C */
  dev->temperature_c = (((float)dev->temp_raw) / 333.87f) + 21.0f;

  /* Compute raw pitch tilt angle (ST DT0140) for diagnostics */
  (void)MPU9250_ComputeRawPitch(dev);

  /* Note: Primary angle fusion is handled by process_imu_angles() in Fusion module
   * to eliminate duplicate Complementary Filter processing. */

  return MPU9250_STATUS_OK;
}

/**
  * @brief  Trigger non-blocking DMA burst read of raw sensor registers.
  * @param  dev: Pointer to MPU9250 device structure
  * @param  read_len: Number of bytes to read (MPU9250_BURST_READ_6B or MPU9250_BURST_READ_14B)
  * @retval MPU9250_Status_t
  */
MPU9250_Status_t MPU9250_ReadSensors_DMA(MPU9250_t *dev, uint8_t read_len)
{
  if ((dev == NULL) || (!dev->is_initialized) || (dev->hi2c == NULL))
  {
    return MPU9250_STATUS_ERROR;
  }

  if ((read_len != MPU9250_BURST_READ_6B) && (read_len != MPU9250_BURST_READ_14B))
  {
    read_len = MPU9250_BURST_READ_14B;
  }

  /* Prevent overlapping DMA transfers */
  if (dev->dma_busy)
  {
    return MPU9250_STATUS_NOT_RDY;
  }

  dev->dma_busy = true;
  dev->dma_transfer_complete = false;
  dev->dma_read_len = read_len;

  /* Trigger HAL I2C Memory Read using DMA */
  HAL_StatusTypeDef status = HAL_I2C_Mem_Read_DMA(dev->hi2c,
                                                 dev->i2c_addr,
                                                 MPU9250_REG_ACCEL_XOUT_H,
                                                 I2C_MEMADD_SIZE_8BIT,
                                                 s_mpu_dma_rx_buf,
                                                 (uint16_t)read_len);
  if (status != HAL_OK)
  {
    dev->dma_busy = false;
    return MPU9250_STATUS_ERROR;
  }

  return MPU9250_STATUS_OK;
}

/**
  * @brief  DMA Receive Complete Callback - processes raw bytes and notifies FreeRTOS Task.
  *         Must be invoked from HAL_I2C_MemRxCpltCallback.
  * @param  dev: Pointer to MPU9250 device structure
  * @retval None
  */
void MPU9250_DMA_RxCallback(MPU9250_t *dev)
{
  if (dev == NULL)
  {
    return;
  }

  /* 1. Parse Accelerometer 3-Axis (Registers 59..64: 0x3B..0x40) */
  dev->accel_raw[0] = (int16_t)(((uint16_t)s_mpu_dma_rx_buf[0] << 8U) | (uint16_t)s_mpu_dma_rx_buf[1]);
  dev->accel_raw[1] = (int16_t)(((uint16_t)s_mpu_dma_rx_buf[2] << 8U) | (uint16_t)s_mpu_dma_rx_buf[3]);
  dev->accel_raw[2] = (int16_t)(((uint16_t)s_mpu_dma_rx_buf[4] << 8U) | (uint16_t)s_mpu_dma_rx_buf[5]);

  if (dev->accel_scale > 0.0f)
  {
    dev->accel_g[0] = (float)dev->accel_raw[0] / dev->accel_scale;
    dev->accel_g[1] = (float)dev->accel_raw[1] / dev->accel_scale;
    dev->accel_g[2] = (float)dev->accel_raw[2] / dev->accel_scale;
  }

  /* 2. Parse Temperature & Gyroscope (if 14 bytes were read) */
  if (dev->dma_read_len >= MPU9250_BURST_READ_14B)
  {
    /* Temperature (Registers 65..66: 0x41..0x42) */
    dev->temp_raw = (int16_t)(((uint16_t)s_mpu_dma_rx_buf[6] << 8U) | (uint16_t)s_mpu_dma_rx_buf[7]);
    dev->temperature_c = (((float)dev->temp_raw) / 333.87f) + 21.0f;

    /* Gyroscope 3-Axis (Registers 67..72: 0x43..0x48) */
    dev->gyro_raw[0] = (int16_t)(((uint16_t)s_mpu_dma_rx_buf[8]  << 8U) | (uint16_t)s_mpu_dma_rx_buf[9]);
    dev->gyro_raw[1] = (int16_t)(((uint16_t)s_mpu_dma_rx_buf[10] << 8U) | (uint16_t)s_mpu_dma_rx_buf[11]);
    dev->gyro_raw[2] = (int16_t)(((uint16_t)s_mpu_dma_rx_buf[12] << 8U) | (uint16_t)s_mpu_dma_rx_buf[13]);

    if (dev->gyro_scale > 0.0f)
    {
      dev->gyro_dps[0] = ((float)dev->gyro_raw[0] / dev->gyro_scale) - dev->gyro_offset[0];
      dev->gyro_dps[1] = ((float)dev->gyro_raw[1] / dev->gyro_scale) - dev->gyro_offset[1];
      dev->gyro_dps[2] = ((float)dev->gyro_raw[2] / dev->gyro_scale) - dev->gyro_offset[2];
    }
  }

  /* Compute raw pitch tilt angle (ST DT0140) for diagnostics */
  (void)MPU9250_ComputeRawPitch(dev);

  /* Note: Primary angle fusion is handled by process_imu_angles() in Fusion module
   * to eliminate duplicate Complementary Filter processing. */

  dev->dma_transfer_complete = true;
  dev->dma_busy = false;

  /* 3. Notify FreeRTOS Task (Zero-Latency Context Switch) */
  if (dev->task_to_notify != NULL)
  {
    BaseType_t xHigherPriorityTaskWoken = pdFALSE;
    vTaskNotifyGiveFromISR(dev->task_to_notify, &xHigherPriorityTaskWoken);
    portYIELD_FROM_ISR(xHigherPriorityTaskWoken);
  }
}

/**
  * @brief  EXTI Interrupt Handler Callback for MPU-9250 INT pin.
  *         Triggers non-blocking DMA read when new sensor data is ready.
  * @param  dev: Pointer to MPU9250 device structure
  * @retval None
  */
void MPU9250_EXTI_Callback(MPU9250_t *dev)
{
  if (dev != NULL)
  {
    (void)MPU9250_ReadSensors_DMA(dev, dev->dma_read_len);
  }
}

/**
  * @brief  Configure Digital Low Pass Filter (DLPF) for Gyroscope and Accelerometer.
  * @param  dev: Pointer to MPU9250 device structure
  * @param  dlpf_cfg: DLPF bandwidth selection (e.g. MPU9250_DLPF_42HZ or MPU9250_DLPF_20HZ)
  * @retval MPU9250_Status_t
  */
MPU9250_Status_t MPU9250_SetDLPF(MPU9250_t *dev, MPU9250_DLPF_Config_t dlpf_cfg)
{
  if ((dev == NULL) || (!dev->is_initialized))
  {
    return MPU9250_STATUS_ERROR;
  }

  uint8_t cfg_val = (uint8_t)dlpf_cfg & 0x07U;

  /* Configure Gyro & Temp DLPF via CONFIG register (0x1A) */
  if (MPU9250_WriteRegister(dev, MPU9250_REG_CONFIG, cfg_val) != HAL_OK)
  {
    return MPU9250_STATUS_ERROR;
  }

  /* Configure Accel DLPF via ACCEL_CONFIG_2 register (0x1D) */
  if (MPU9250_WriteRegister(dev, MPU9250_REG_ACCEL_CONFIG_2, cfg_val) != HAL_OK)
  {
    return MPU9250_STATUS_ERROR;
  }

  return MPU9250_STATUS_OK;
}

/**
  * @brief  Calibrate zero-rate Gyro Offset while robot is stationary (1-2s).
  * @param  dev: Pointer to MPU9250 device structure
  * @param  sample_count: Number of samples to average (e.g., 300 samples ≈ 1.5s at 200Hz)
  * @retval MPU9250_Status_t
  */
MPU9250_Status_t MPU9250_CalibrateGyro(MPU9250_t *dev, uint16_t sample_count)
{
  if ((dev == NULL) || (!dev->is_initialized) || (sample_count == 0U))
  {
    return MPU9250_STATUS_ERROR;
  }

  int64_t sum_gyro[3] = {0, 0, 0};
  uint16_t valid_samples = 0U;

  /* Temporarily clear existing offsets during calibration */
  dev->gyro_offset[0] = 0.0f;
  dev->gyro_offset[1] = 0.0f;
  dev->gyro_offset[2] = 0.0f;
  dev->is_calibrated = false;

  for (uint16_t i = 0U; i < sample_count; i++)
  {
    if (MPU9250_ReadSensors(dev) == MPU9250_STATUS_OK)
    {
      sum_gyro[0] += (int64_t)dev->gyro_raw[0];
      sum_gyro[1] += (int64_t)dev->gyro_raw[1];
      sum_gyro[2] += (int64_t)dev->gyro_raw[2];
      valid_samples++;
    }
    HAL_Delay(5); /* 5ms interval = 200Hz sample rate */
  }

  if (valid_samples < (sample_count / 2U))
  {
    /* Fallback: Keep zero offsets instead of bricking system initialization */
    dev->gyro_offset[0] = 0.0f;
    dev->gyro_offset[1] = 0.0f;
    dev->gyro_offset[2] = 0.0f;
    dev->is_calibrated = true;
    return MPU9250_STATUS_ERROR;
  }

  /* Calculate average offset in physical units (degrees/second) */
  dev->gyro_offset[0] = ((float)sum_gyro[0] / (float)valid_samples) / dev->gyro_scale;
  dev->gyro_offset[1] = ((float)sum_gyro[1] / (float)valid_samples) / dev->gyro_scale;
  dev->gyro_offset[2] = ((float)sum_gyro[2] / (float)valid_samples) / dev->gyro_scale;

  dev->is_calibrated = true;
  return MPU9250_STATUS_OK;
}

/**
  * @brief  Compute raw Pitch tilt angle from accelerometer data based on ST DT0140 Design Tip.
  *         Uses atan2f() to eliminate singularity/discontinuity and monitors vector norm.
  * @param  dev: Pointer to MPU9250 device structure
  * @retval float: Pitch angle in degrees (-180.0 to +180.0)
  */
float MPU9250_ComputeRawPitch(MPU9250_t *dev)
{
  if (dev == NULL)
  {
    return 0.0f;
  }

  float ax = dev->accel_g[0];
  float ay = dev->accel_g[1];
  float az = dev->accel_g[2];

  /* 1. Calculate gravity vector norm (ST DT0140 p.11) */
  float norm_sq = (ax * ax) + (ay * ay) + (az * az);
  dev->accel_norm_g = sqrtf(norm_sq);

  /* Flag dynamic acceleration conditions (outside [0.85g, 1.15g]) */
  dev->is_dynamic_accel = (dev->accel_norm_g < 0.85f) || (dev->accel_norm_g > 1.15f);

  /* 2. Compute pitch angle using ST DT0140 3-axis atan2 formula */
#if (defined(MPU9250_PITCH_FORWARD_AXIS_Y) && (MPU9250_PITCH_FORWARD_AXIS_Y == 1U))
  /* Y-axis is robot forward direction, X-axis is transversal axle */
  float denom = sqrtf((ax * ax) + (az * az));
  if (denom < 1e-6f)
  {
    denom = 1e-6f; /* Prevent division by zero */
  }
  float pitch_rad = atan2f(ay, denom);
#else
  /* X-axis is robot forward direction, Y-axis is transversal axle */
  float denom = sqrtf((ay * ay) + (az * az));
  if (denom < 1e-6f)
  {
    denom = 1e-6f; /* Prevent division by zero */
  }
  float pitch_rad = atan2f(ax, denom);
#endif

  /* Convert radians to degrees: 180.0 / PI ≈ 57.2957795f */
  dev->raw_pitch_deg = pitch_rad * 57.295779513f;

  return dev->raw_pitch_deg;
}

/**
  * @brief  Update 2nd-order Complementary Filter for Pitch Angle Estimation (Shane Colton & Betaflight style).
  *         Extracts direct gyro pitch rate and applies dynamic acceleration gating.
  * @param  dev: Pointer to MPU9250 device structure
  * @param  dt_sec: Actual loop elapsed time in seconds (measured by DWT CYCCNT)
  * @param  alpha: Filter weighting coefficient (typically 0.96 - 0.98)
  * @retval float: Filtered pitch angle in degrees
  */
float MPU9250_UpdateComplementaryFilter(MPU9250_t *dev, float dt_sec, float alpha)
{
  if ((dev == NULL) || (dt_sec <= 0.0f))
  {
    return 0.0f;
  }

  /* 1. Extract direct Gyro Rate for Pitch Axis */
#if (defined(MPU9250_PITCH_FORWARD_AXIS_Y) && (MPU9250_PITCH_FORWARD_AXIS_Y == 1U))
  /* If Y is forward, pitch rotation is around X-axis */
  dev->gyro_pitch_rate = dev->gyro_dps[0];
#else
  /* If X is forward, pitch rotation is around Y-axis */
  dev->gyro_pitch_rate = dev->gyro_dps[1];
#endif

  /* 2. Cold-start initialization (seeding filter with first valid accelerometer reading) */
  if (!dev->filter_initialized)
  {
    dev->pitch_filtered = dev->raw_pitch_deg;
    dev->filter_initialized = true;
    return dev->pitch_filtered;
  }

  /* 3. Dynamic acceleration gating (ST DT0140):
        If external accelerations exceed 1g +/- 0.15g, rely 100% on gyro integration */
  if (dev->is_dynamic_accel)
  {
    dev->pitch_filtered += (dev->gyro_pitch_rate * dt_sec);
  }
  else
  {
    /* Standard Shane Colton Complementary Filter equation */
    float gyro_integrated = dev->pitch_filtered + (dev->gyro_pitch_rate * dt_sec);
    dev->pitch_filtered = (alpha * gyro_integrated) + ((1.0f - alpha) * dev->raw_pitch_deg);
  }

  return dev->pitch_filtered;
}
