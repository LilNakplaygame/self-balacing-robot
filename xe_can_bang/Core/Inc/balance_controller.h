/**
  ******************************************************************************
  * @file           : balance_controller.h
  * @brief          : Cascaded Double-Loop PID Controller for Self-Balancing Robot.
  *                   Target MCU : STM32F103C8T6 (72MHz).
  *                   Standards  : MISRA C:2012, Barr Group Embedded C.
  ******************************************************************************
  * @attention
  *
  * Architecture Overview:
  * 1. Inner Loop (Balance PD/PID):
  *    - Execution rate: 200Hz (dt = 0.005s / 5ms).
  *    - Input: error_angle = pitch_angle - pitch_target.
  *    - D term: direct gyro angular velocity (gyro_x_rate) to prevent noise amplification.
  *    - Output: base_pwm clamped to [-255.0, 255.0].
  *
  * 2. Outer Loop (Speed PI):
  *    - Execution rate: 20Hz (dt = 0.050s / 50ms, divider = 10).
  *    - Input: error_speed = measured_speed - target_speed.
  *    - Output: pitch_target clamped strictly to [-7.0, 7.0] degrees for anti-tip safety.
  *
  * 3. Motor Mixing & Fall-Down Cut-Off:
  *    - Left PWM  = base_pwm + turn_pwm.
  *    - Right PWM = base_pwm - turn_pwm.
  *    - Emergency Stop: triggers when |pitch_angle| > 45.0 degrees.
  ******************************************************************************
  */

#ifndef BALANCE_CONTROLLER_H
#define BALANCE_CONTROLLER_H

#ifdef __cplusplus
extern "C" {
#endif

/* Includes ------------------------------------------------------------------*/
#include "stm32f1xx_hal.h"
#include <stdint.h>
#include <stdbool.h>
#include <math.h>

/* Exported Constants & Configuration Macros ---------------------------------*/

/* Timing & Frequency Settings */
#define BALANCE_INNER_FREQ_HZ           (200U)
#define BALANCE_INNER_DT_DEFAULT_SEC    (0.005f)   /* 5ms */
#define BALANCE_OUTER_DIVIDER           (10U)      /* 200Hz / 10 = 20Hz (50ms) */
#define BALANCE_OUTER_DT_DEFAULT_SEC    (0.050f)   /* 50ms */

/* Complementary Filter Weight */
#define BALANCE_COMP_FILTER_ALPHA       (0.98f)
#define BALANCE_COMP_FILTER_BETA        (0.02f)

/* PID Output & Clamping Limits */
#define BALANCE_PWM_MAX                 (255.0f)
#define BALANCE_PWM_MIN                 (-255.0f)
#define BALANCE_INNER_INTEGRAL_MAX      (100.0f)
#define BALANCE_INNER_INTEGRAL_MIN      (-100.0f)

/* Outer Loop (Speed) Clamping Limits */
#define BALANCE_PITCH_TARGET_MAX_DEG    (7.0f)     /* Safe angle tilt limit (degrees) */
#define BALANCE_PITCH_TARGET_MIN_DEG    (-7.0f)
#define BALANCE_OUTER_INTEGRAL_MAX      (500.0f)
#define BALANCE_OUTER_INTEGRAL_MIN      (-500.0f)

/* Safety Fall-Down Limits */
#define BALANCE_FALL_LIMIT_DEG          (45.0f)    /* Cut-off when exceeding 45 degrees */
#define BALANCE_REARM_LIMIT_DEG         (5.0f)     /* Auto re-arm when upright within 5 degrees */

/* L298N Driver Scale Mapping ([-255, 255] -> [-1000, 1000]) */
#define BALANCE_MOTOR_DRIVER_MAX_TICKS  (1000.0f)

/* Motor Speed & Acceleration Clamping & Soft Deadband Compensation */
#define BALANCE_ANGLE_DEADZONE_DEG      (0.0f)          /* Xóa bỏ vùng chết: Phản xạ kéo lại ngay khi góc lệch khỏi 0.0 độ */
#define BALANCE_DEADBAND_RAMP_DEG       (0.20f)         /* Ngưỡng góc bù 100% Deadband: 0.20 độ giúp bơm đủ mô-men thắng ma sát tức thì */
#define BALANCE_MOTOR_DEADBAND_TICKS    ((int16_t)220)  /* Mức bù Deadband: 220 ticks (22% PWM) thắng sụt áp 2V L298N & ma sát JGB37 */
#define BALANCE_MOTOR_CMD_MAX           ((int16_t)850)  /* Nâng trần công suất tối đa lên 85% (850/1000) đảm bảo lực giật kéo mạnh */
#define BALANCE_SLEW_RATE_ENABLE        (0U)            /* 0U: Bỏ bộ lọc dốc xung để phản xạ bước nhảy tức thì; 1U: Bật Slew Rate */
#define BALANCE_SLEW_RATE_MAX_TICKS     ((int16_t)250)  /* Gia tốc tối đa nếu bật Slew Rate (250 ticks / 5ms) */
#define BALANCE_PITCH_ZERO_OFFSET_DEG   (0.0f)          /* Điểm cân bằng cơ khí (Mechanical zero-point offset) */

/* Exported Types ------------------------------------------------------------*/

/**
 * @brief Inner Loop (Balance PD/PID) Parameters
 */
typedef struct
{
    float Kp;               /*!< Proportional gain for angle error */
    float Ki;               /*!< Integral gain for steady-state angle error */
    float Kd;               /*!< Derivative gain from direct gyro rate */
    float integral_min;     /*!< Lower anti-windup clamping threshold */
    float integral_max;     /*!< Upper anti-windup clamping threshold */
} InnerPID_Params_t;

/**
 * @brief Outer Loop (Speed PI) Parameters
 */
typedef struct
{
    float Kp;               /*!< Proportional gain for speed error */
    float Ki;               /*!< Integral gain for position holding */
    float integral_min;     /*!< Lower anti-windup clamping threshold */
    float integral_max;     /*!< Upper anti-windup clamping threshold */
} OuterPID_Params_t;

/**
 * @brief Real-time runtime telemetry and state variables
 */
typedef struct
{
    /* IMU Tilt State */
    float   pitch_angle;        /*!< Estimated pitch angle after Complementary Filter (deg) */
    float   gyro_pitch_rate;    /*!< Pitch angular velocity from Gyroscope (deg/s) */
    float   pitch_zero_offset;  /*!< Mechanical zero-point offset (deg) */

    /* Inner Loop (Balance) States */
    float   pitch_target;       /*!< Target tilt angle generated by outer loop (deg) */
    float   error_angle;        /*!< Angle error: pitch_angle - pitch_target (deg) */
    float   angle_integral;     /*!< Clamped integral accumulator for angle loop */
    float   base_pwm;           /*!< Output of inner balance PID [-255, 255] */

    /* Outer Loop (Speed) States */
    float   measured_speed;     /*!< Filtered average speed from encoders (RPM) */
    float   target_speed;       /*!< Desired forward/backward speed (RPM) */
    float   error_speed;        /*!< Speed error: measured_speed - target_speed */
    float   speed_integral;     /*!< Clamped integral accumulator for speed loop */
    float   pitch_target_raw;   /*!< Raw calculated pitch target before clamping */

    /* Steering & Mixing */
    float   turn_pwm;           /*!< Differential steering offset added/subtracted */
    float   pwm_left;           /*!< Final Left PWM command [-255, 255] */
    float   pwm_right;          /*!< Final Right PWM command [-255, 255] */
    int16_t motor_cmd_left;     /*!< Scaled output for L298N driver [-1000, 1000] */
    int16_t motor_cmd_right;    /*!< Scaled output for L298N driver [-1000, 1000] */

    /* Safety & Scheduler States */
    bool    is_emergency_stop;  /*!< True if robot has fallen down (|pitch| > 45 deg) */
    uint8_t outer_loop_divider; /*!< Cycle counter for outer loop decimation (1 to 10) */
} BalanceState_t;

/**
 * @brief Master Balance Controller Handle
 */
typedef struct
{
    InnerPID_Params_t inner_params; /*!< Inner loop tuning parameters */
    OuterPID_Params_t outer_params; /*!< Outer loop tuning parameters */
    BalanceState_t    state;        /*!< Runtime states and outputs */
} BalanceController_t;

/* Exported Functions Prototypes ---------------------------------------------*/

/**
 * @brief  Khởi tạo bộ điều khiển cân bằng với các tham số mặc định an toàn.
 * @param  ctrl: Con trỏ tới cấu trúc BalanceController_t.
 */
void BalanceController_Init(BalanceController_t *ctrl);

/**
 * @brief  Cài đặt thông số PID vòng trong (Balance PD/PID).
 * @param  ctrl: Con trỏ tới cấu trúc BalanceController_t.
 * @param  kp: Hệ số tỉ lệ góc Kp.
 * @param  ki: Hệ số tích phân góc Ki (thường = 0 hoặc rất nhỏ).
 * @param  kd: Hệ số vi phân góc Kd (nhân với gyro_x_rate).
 */
void BalanceController_SetInnerGains(BalanceController_t *ctrl, float kp, float ki, float kd);

/**
 * @brief  Cài đặt thông số PI vòng ngoài (Speed PI).
 * @param  ctrl: Con trỏ tới cấu trúc BalanceController_t.
 * @param  kp: Hệ số tỉ lệ tốc độ Kp.
 * @param  ki: Hệ số tích phân tốc độ Ki.
 */
void BalanceController_SetOuterGains(BalanceController_t *ctrl, float kp, float ki);

/**
 * @brief  Cài đặt điểm cân bằng cơ khí (Mechanical zero-point offset).
 * @param  ctrl: Con trỏ tới cấu trúc BalanceController_t.
 * @param  offset_deg: Góc lệch cơ khí (độ), nằm trong khoảng [-10.0, 10.0].
 */
void BalanceController_SetZeroOffset(BalanceController_t *ctrl, float offset_deg);

/**
 * @brief  Lấy điểm cân bằng cơ khí hiện tại.
 * @param  ctrl: Con trỏ tới cấu trúc BalanceController_t.
 * @retval Góc lệch cơ khí (độ).
 */
float BalanceController_GetZeroOffset(const BalanceController_t *ctrl);

/**
 * @brief  Đặt vận tốc mục tiêu (tiến/lùi) cho xe.
 * @param  ctrl: Con trỏ tới cấu trúc BalanceController_t.
 * @param  target_speed: Vận tốc mong muốn (đơn vị: RPM).
 */
void BalanceController_SetTargetSpeed(BalanceController_t *ctrl, float target_speed);

/**
 * @brief  Đặt độ lệch PWM vi sai để điều hướng rẽ trái/phải.
 * @param  ctrl: Con trỏ tới cấu trúc BalanceController_t.
 * @param  turn_pwm: Giá trị bù PWM rẽ [-100.0, 100.0].
 */
void BalanceController_SetTurnPwm(BalanceController_t *ctrl, float turn_pwm);

/**
 * @brief  Xóa toàn bộ các bộ tích phân (Anti-windup reset khi dừng hoặc ngã).
 * @param  ctrl: Con trỏ tới cấu trúc BalanceController_t.
 */
void BalanceController_ResetIntegrals(BalanceController_t *ctrl);

/**
 * @brief  Thực thi 1 chu kỳ hoàn chỉnh của thuật toán Cascaded Double-Loop PID (200Hz).
 *         Hàm này tự động quản lý:
 *         - Bộ chia tần 10:1 kích hoạt Outer Loop (Speed PI) ở 20Hz
 *         - Inner Loop (Balance PD) ở 200Hz
 *         - Motor Mixing và Safety Fall-Down Cut-Off (|pitch| > 45 độ)
 * @param  ctrl: Con trỏ tới cấu trúc BalanceController_t.
 * @param  pitch_angle: Góc nghiêng sau lọc (MPU Complementary Filter) (deg).
 * @param  gyro_pitch_rate: Vận tốc góc quanh trục nghiêng từ Gyroscope (deg/s, đã trừ bias tĩnh).
 * @param  speed_left: Vận tốc bánh trái từ Encoder (RPM).
 * @param  speed_right: Vận tốc bánh phải từ Encoder (RPM).
 * @param  dt_sec: Chu kỳ lấy mẫu thực tế (giây, thường xấp xỉ 0.005s).
 */
void BalanceController_Step(BalanceController_t *ctrl,
                            float pitch_angle,
                            float gyro_pitch_rate,
                            float speed_left,
                            float speed_right,
                            float dt_sec);

#ifdef __cplusplus
}
#endif

#endif /* BALANCE_CONTROLLER_H */
