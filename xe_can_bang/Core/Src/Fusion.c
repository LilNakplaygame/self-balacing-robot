/**
  ******************************************************************************
  * @file           : Fusion.c
  * @brief          : IMU Sensor Fusion Complementary Filter Implementation.
  *                   Fuses Accel, Gyro, and Mag data into Euler angles (Roll, Pitch, Yaw).
  *                   Standards: MISRA C:2012, Barr Group Embedded C.
  ******************************************************************************
  */

/* Includes ------------------------------------------------------------------*/
#include "Fusion.h"
#include <stdio.h>
#include <math.h>
#include <stdbool.h>

/* Private Constants ---------------------------------------------------------*/
static const float FUSION_TAU = FUSION_TAU_DEFAULT;

/* Private Variables (Static Persistent State) -------------------------------*/
static vector_t s_local_angle = {0.0f, 0.0f, 0.0f};
static bool     s_is_initialized = false;

/* Exported Functions --------------------------------------------------------*/

/**
  * @brief  Process IMU measurements to estimate orientation angles (Roll, Pitch, Yaw).
  * @param  acc: Accelerometer vector in engineering units (g)
  * @param  gyr: Gyroscope angular rate vector in engineering units (deg/s)
  * @param  mag: Magnetometer vector (pass {0, 0, 0} if unused or bypassed)
  * @param  dt:  Sampling period in seconds (e.g. 0.005s for 200Hz)
  * @retval vector_t: Estimated angles in degrees {x: Roll, y: Pitch, z: Yaw}
  */
vector_t process_imu_angles(vector_t acc, vector_t gyr, vector_t mag, double dt)
{
    /* Defensive check on dt to prevent division by zero or NaN propagation */
    if ((dt <= 0.0) || (dt > 0.1))
    {
        dt = 0.005; /* Fallback to nominal 200Hz (5ms) period */
    }

    float const dt_f = (float)dt;
    float const alpha = FUSION_TAU / (FUSION_TAU + dt_f);

    /* 1. Calculate static tilt angles from Accelerometer (in degrees) */
    float const roll_deg = atan2f(acc.y, acc.z) * RAD_TO_DEG;
    float const denom_pitch = sqrtf((acc.y * acc.y) + (acc.z * acc.z));
    float const pitch_deg = atan2f(-acc.x, denom_pitch) * RAD_TO_DEG;

    /* 2. Calculate Yaw angle:
     *    - If Magnetometer vector is non-zero, compute heading from atan2(mag.x, mag.y).
     *    - If Magnetometer is disabled (all zeros due to DC motor EMI), integrate gyro Z.
     */
    float yaw_deg;
    float const mag_sq = (mag.x * mag.x) + (mag.y * mag.y);
    if (mag_sq > 1e-4f)
    {
        yaw_deg = atan2f(mag.x, mag.y) * RAD_TO_DEG;
    }
    else
    {
        yaw_deg = s_local_angle.z + (gyr.z * dt_f);
    }

    /* 3. Cold-Start Seeding:
     *    On first run or after reset, initialize angles immediately to prevent
     *    0.5s - 1.0s convergence delay and avoid motor jerking at boot.
     */
    if (!s_is_initialized)
    {
        s_local_angle.x = roll_deg;
        s_local_angle.y = pitch_deg;
        s_local_angle.z = yaw_deg;
        s_is_initialized = true;
        return s_local_angle;
    }

    /* 4. Complementary Filter Integration:
     *    Angle = alpha * (Angle + Gyro_rate * dt) + (1.0 - alpha) * Accel_Angle
     */
    s_local_angle.x = (alpha * (s_local_angle.x + (gyr.x * dt_f))) + ((1.0f - alpha) * roll_deg);
    s_local_angle.y = (alpha * (s_local_angle.y + (gyr.y * dt_f))) + ((1.0f - alpha) * pitch_deg);
    s_local_angle.z = yaw_deg;

    return s_local_angle;
}

/**
  * @brief  Reset the internal state of the Fusion filter.
  */
void Fusion_Reset(void)
{
    s_local_angle.x = 0.0f;
    s_local_angle.y = 0.0f;
    s_local_angle.z = 0.0f;
    s_is_initialized = false;
}

/**
  * @brief  Set/seed internal orientation angles directly.
  */
void Fusion_SetAngles(float roll_deg, float pitch_deg, float yaw_deg)
{
    s_local_angle.x = roll_deg;
    s_local_angle.y = pitch_deg;
    s_local_angle.z = yaw_deg;
    s_is_initialized = true;
}

/**
  * @brief  Get current estimated angles without stepping filter.
  */
vector_t Fusion_GetAngles(void)
{
    return s_local_angle;
}
