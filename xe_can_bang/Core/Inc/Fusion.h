/**
  ******************************************************************************
  * @file           : Fusion.h
  * @brief          : Header for IMU Sensor Fusion Complementary Filter.
  *                   Calculates Roll, Pitch, and Yaw orientation angles.
  *                   Standards: MISRA C:2012, Barr Group Embedded C.
  ******************************************************************************
  */

#ifndef FUSION_H
#define FUSION_H

#ifdef __cplusplus
extern "C" {
#endif

/* Includes ------------------------------------------------------------------*/
#include <stdint.h>
#include <stdbool.h>
#include <math.h>

/* Exported Constants & Configuration Macros ---------------------------------*/
#ifndef RAD_TO_DEG
#define RAD_TO_DEG                    (57.29577951308232f) /* 180.0f / PI */
#endif

#ifndef DEG_TO_RAD
#define DEG_TO_RAD                    (0.017453292519943f) /* PI / 180.0f */
#endif

#define FUSION_TAU_DEFAULT            (0.1f)               /* Filter time constant (seconds) */

/*
 * Configuration for robot balance axis:
 * 1U: Balance pitch tilt is Y-axis (angles.y, gyr.y) - standard user formula
 * 0U: Balance pitch tilt is X-axis (angles.x, gyr.x)
 */
#define FUSION_BALANCE_AXIS_PITCH_Y   (1U)

/* Exported Types ------------------------------------------------------------*/

/**
 * @brief 3D Cartesian vector structure for IMU data and orientation angles.
 */
typedef struct {
    float x; /*!< X-axis component (Roll angle in degrees or X-axis sensor measurement) */
    float y; /*!< Y-axis component (Pitch angle in degrees or Y-axis sensor measurement) */
    float z; /*!< Z-axis component (Yaw angle in degrees or Z-axis sensor measurement) */
} vector_t;

/* Exported Function Prototypes ----------------------------------------------*/

/**
 * @brief  Process IMU measurements to estimate orientation angles (Roll, Pitch, Yaw).
 *         Fuses Accelerometer and Gyroscope with a Complementary Filter (TAU = 0.1s).
 *         Includes Cold-Start Seeding to eliminate initial power-up convergence delay.
 * @param  acc: Accelerometer vector in engineering units (g)
 * @param  gyr: Gyroscope angular rate vector in engineering units (deg/s)
 * @param  mag: Magnetometer vector (pass {0, 0, 0} if unused or bypassed)
 * @param  dt:  Sampling period in seconds (e.g. 0.005s for 200Hz)
 * @retval vector_t: Estimated angles in degrees {x: Roll, y: Pitch, z: Yaw}
 */
vector_t process_imu_angles(vector_t acc, vector_t gyr, vector_t mag, double dt);

/**
 * @brief  Reset the internal state of the Fusion filter.
 *         Causes the next sample to perform a cold-start initialization.
 */
void Fusion_Reset(void);

/**
 * @brief  Set/seed internal orientation angles directly.
 * @param  roll_deg:  Roll angle in degrees
 * @param  pitch_deg: Pitch angle in degrees
 * @param  yaw_deg:   Yaw angle in degrees
 */
void Fusion_SetAngles(float roll_deg, float pitch_deg, float yaw_deg);

/**
 * @brief  Get the current estimated orientation angles without executing an update step.
 * @retval vector_t: Current angles in degrees {x: Roll, y: Pitch, z: Yaw}
 */
vector_t Fusion_GetAngles(void);

#ifdef __cplusplus
}
#endif

#endif /* FUSION_H */
