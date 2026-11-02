/**
  ******************************************************************************
  * @file           : mpu9250.h
  * @brief          : Header for InvenSense MPU-9250 MotionTracking Driver.
  *                   Configured for 6-DOF (Accel + Gyro) operation on 2-Wheel
  *                   Self-Balancing Robot. AK8963 Magnetometer is isolated
  *                   to prevent DC motor electromagnetic interference (EMI).
  ******************************************************************************
  */

#ifndef __MPU9250_H
#define __MPU9250_H

#ifdef __cplusplus
extern "C" {
#endif

/* Includes ------------------------------------------------------------------*/
#include "main.h"
#include <stdint.h>
#include <stdbool.h>
#include <math.h>
#include "FreeRTOS.h"
#include "task.h"

/* Exported constants --------------------------------------------------------*/
#define MPU9250_I2C_ADDR_DEFAULT       (0x68U << 1U)  /* AD0 pin = GND */
#define MPU9250_I2C_ADDR_ALT           (0x69U << 1U)  /* AD0 pin = VDD */

#define MPU9250_WHO_AM_I_DEFAULT       0x71U          /* MPU-9250 ID */
#define MPU9255_WHO_AM_I_VAL           0x73U          /* MPU-9255 variant */
#define MPU6500_WHO_AM_I_VAL           0x70U          /* MPU-6500 internal die */
#define MPU6050_WHO_AM_I_VAL           0x68U          /* MPU-6050 standard ID */

/* Burst Read Length Definitions */
#define MPU9250_BURST_READ_14B         14U            /* Accel (6B) + Temp (2B) + Gyro (6B) */
#define MPU9250_BURST_READ_6B          6U             /* Accel (6B) only */

/* Hardware Interrupt Configuration (0 = Timer/Task loop DMA, 1 = EXTI pin triggers DMA) */
#ifndef MPU9250_USE_INT_PIN
#define MPU9250_USE_INT_PIN            0U
#endif

#define MPU9250_INT_PIN                GPIO_PIN_5
#define MPU9250_INT_PORT               GPIOB

/* Register Map (PS-MPU-9250A-01) --------------------------------------------*/
#define MPU9250_REG_SMPLRT_DIV         0x19U
#define MPU9250_REG_CONFIG             0x1AU
#define MPU9250_REG_GYRO_CONFIG        0x1BU
#define MPU9250_REG_ACCEL_CONFIG       0x1CU
#define MPU9250_REG_ACCEL_CONFIG_2     0x1DU
#define MPU9250_REG_LP_ACCEL_ODR       0x1EU
#define MPU9250_REG_WOM_THR            0x1FU
#define MPU9250_REG_FIFO_EN            0x23U
#define MPU9250_REG_INT_PIN_CFG        0x37U
#define MPU9250_REG_INT_ENABLE         0x38U
#define MPU9250_REG_INT_STATUS         0x3AU
#define MPU9250_REG_ACCEL_XOUT_H       0x3BU
#define MPU9250_REG_ACCEL_XOUT_L       0x3CU
#define MPU9250_REG_ACCEL_YOUT_H       0x3DU
#define MPU9250_REG_ACCEL_YOUT_L       0x3EU
#define MPU9250_REG_ACCEL_ZOUT_H       0x3FU
#define MPU9250_REG_ACCEL_ZOUT_L       0x40U
#define MPU9250_REG_TEMP_OUT_H         0x41U
#define MPU9250_REG_TEMP_OUT_L         0x42U
#define MPU9250_REG_GYRO_XOUT_H        0x43U
#define MPU9250_REG_GYRO_XOUT_L        0x44U
#define MPU9250_REG_GYRO_YOUT_H        0x45U
#define MPU9250_REG_GYRO_YOUT_L        0x46U
#define MPU9250_REG_GYRO_ZOUT_H        0x47U
#define MPU9250_REG_GYRO_ZOUT_L        0x48U
#define MPU9250_REG_USER_CTRL          0x6AU
#define MPU9250_REG_PWR_MGMT_1         0x6BU
#define MPU9250_REG_PWR_MGMT_2         0x6CU
#define MPU9250_REG_WHO_AM_I           0x75U

/* Full Scale Range Configurations -------------------------------------------*/
typedef enum {
  MPU9250_GYRO_FS_250DPS  = 0x00U,
  MPU9250_GYRO_FS_500DPS  = 0x08U,
  MPU9250_GYRO_FS_1000DPS = 0x10U,
  MPU9250_GYRO_FS_2000DPS = 0x18U
} MPU9250_Gyro_FSR_t;

typedef enum {
  MPU9250_ACCEL_FS_2G  = 0x00U,
  MPU9250_ACCEL_FS_4G  = 0x08U,
  MPU9250_ACCEL_FS_8G  = 0x10U,
  MPU9250_ACCEL_FS_16G = 0x18U
} MPU9250_Accel_FSR_t;

/* Digital Low Pass Filter (DLPF) Configurations */
typedef enum {
  MPU9250_DLPF_250HZ = 0x00U,
  MPU9250_DLPF_184HZ = 0x01U,
  MPU9250_DLPF_92HZ  = 0x02U,
  MPU9250_DLPF_42HZ  = 0x03U, /* Gyro 41Hz, Accel 41Hz (5.9ms delay) */
  MPU9250_DLPF_20HZ  = 0x04U, /* Gyro 20Hz, Accel 20Hz (9.9ms delay) */
  MPU9250_DLPF_10HZ  = 0x05U,
  MPU9250_DLPF_5HZ   = 0x06U
} MPU9250_DLPF_Config_t;

/* Orientation of Robot Forward Tilt Axis:
   0 = X-axis is forward tilt (Pitch rotates around Y)
   1 = Y-axis is forward tilt (Pitch rotates around X) */
#ifndef MPU9250_PITCH_FORWARD_AXIS_Y
#define MPU9250_PITCH_FORWARD_AXIS_Y   0U
#endif

/* Default Weighting Factor for Complementary Filter (0.98 as per specification) */
#ifndef COMPLEMENTARY_FILTER_ALPHA_DEFAULT
#define COMPLEMENTARY_FILTER_ALPHA_DEFAULT  0.98f
#endif

/* Driver Status Code --------------------------------------------------------*/
typedef enum {
  MPU9250_STATUS_OK       = 0x00U,
  MPU9250_STATUS_ERROR    = 0x01U,
  MPU9250_STATUS_TIMEOUT  = 0x02U,
  MPU9250_STATUS_ID_ERR   = 0x03U,
  MPU9250_STATUS_NOT_RDY  = 0x04U
} MPU9250_Status_t;

/* Device Data Structure -----------------------------------------------------*/
typedef struct {
  I2C_HandleTypeDef *hi2c;
  DMA_HandleTypeDef *hdma_rx;
  uint16_t          i2c_addr;
  uint8_t           who_am_i;
  bool              is_initialized;

  /* DMA & FreeRTOS Event Notification */
  TaskHandle_t      task_to_notify;
  volatile bool     dma_transfer_complete;
  volatile bool     dma_busy;
  uint8_t           dma_read_len;

  /* Raw 16-bit register values */
  int16_t accel_raw[3];  /* X, Y, Z */
  int16_t gyro_raw[3];   /* X, Y, Z */
  int16_t temp_raw;

  /* Scaled physical values */
  float accel_g[3];      /* In units of g (9.81 m/s^2) */
  float gyro_dps[3];     /* In units of degrees/second */
  float temperature_c;   /* In degrees Celsius */

  /* Sensitivity scale factors */
  float accel_scale;
  float gyro_scale;

  /* Gyro Offset Calibration */
  float gyro_offset[3];       /* In units of degrees/second (dps) */
  bool  is_calibrated;

  /* Computed Tilt Angle (ST DT0140 Standard) */
  float raw_pitch_deg;        /* Raw pitch tilt angle computed from Accel */
  float accel_norm_g;         /* Magnitude of gravity vector: sqrt(ax^2+ay^2+az^2) */
  bool  is_dynamic_accel;     /* True if norm deviates from 1.0g (> ±0.15g) */

  /* Complementary Filter Output & Direct Gyro Rate (Betaflight Architecture) */
  float pitch_filtered;       /* Fused pitch angle in degrees */
  float gyro_pitch_rate;      /* Direct angular velocity around pitch axis (deg/s) */
  bool  filter_initialized;   /* True once cold-start transient is seeded */
} MPU9250_t;

/* Exported functions prototypes ---------------------------------------------*/
HAL_StatusTypeDef MPU9250_ClearBus_Recovery(void);
MPU9250_Status_t MPU9250_Init(MPU9250_t *dev, I2C_HandleTypeDef *hi2c, uint8_t dev_addr_7bit);
MPU9250_Status_t MPU9250_Init_DMA(MPU9250_t *dev, I2C_HandleTypeDef *hi2c, DMA_HandleTypeDef *hdma_rx, uint8_t dev_addr_7bit);
MPU9250_Status_t MPU9250_TestConnection(MPU9250_t *dev);
MPU9250_Status_t MPU9250_ReadSensors(MPU9250_t *dev);
MPU9250_Status_t MPU9250_ReadSensors_DMA(MPU9250_t *dev, uint8_t read_len);
void             MPU9250_DMA_RxCallback(MPU9250_t *dev);
void             MPU9250_EXTI_Callback(MPU9250_t *dev);
MPU9250_Status_t MPU9250_SetDLPF(MPU9250_t *dev, MPU9250_DLPF_Config_t dlpf_cfg);
MPU9250_Status_t MPU9250_CalibrateGyro(MPU9250_t *dev, uint16_t sample_count);
float            MPU9250_ComputeRawPitch(MPU9250_t *dev);
float            MPU9250_UpdateComplementaryFilter(MPU9250_t *dev, float dt_sec, float alpha);

#ifdef __cplusplus
}
#endif

#endif /* __MPU9250_H */
