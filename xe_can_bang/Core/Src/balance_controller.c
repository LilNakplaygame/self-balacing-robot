/**
  ******************************************************************************
  * @file           : balance_controller.c
  * @brief          : Cascaded Double-Loop PID Implementation for Self-Balancing Robot.
  *                   Target MCU : STM32F103C8T6 (72MHz).
  *                   Standards  : MISRA C:2012, Barr Group Embedded C.
  ******************************************************************************
  */

/* Includes ------------------------------------------------------------------*/
#include "balance_controller.h"

/* Private Functions ---------------------------------------------------------*/

/**
  * @brief  Hàm kẹp giá trị giới hạn số thực (Saturate / Constrain).
  * @param  val: Giá trị cần kiểm tra.
  * @param  min_val: Ngưỡng cận dưới.
  * @param  max_val: Ngưỡng cận trên.
  * @retval Giá trị đã được kẹp trong đoạn [min_val, max_val].
  */
static inline float Balance_Constrain(float val, float min_val, float max_val)
{
    if (val > max_val)
    {
        return max_val;
    }
    if (val < min_val)
    {
        return min_val;
    }
    return val;
}

/* Public Functions Implementation -------------------------------------------*/

/**
  * @brief  Khởi tạo bộ điều khiển cân bằng với các tham số mặc định an toàn.
  * @param  ctrl: Con trỏ tới cấu trúc BalanceController_t.
  */
void BalanceController_Init(BalanceController_t *ctrl)
{
    if (ctrl == NULL)
    {
        return;
    }

    /* 1. Tham số mặc định cho Vòng trong (Balance PD Loop - 200Hz) */
    ctrl->inner_params.Kp           = 8.0f;  /* Kp = 8.0f: Đủ mô-men kéo khi nghiêng, kết hợp bù ma sát L298N */
    ctrl->inner_params.Ki           = 0.0f;  /* Khâu tích phân = 0 trong giai đoạn đầu */
    ctrl->inner_params.Kd           = 0.26f; /* Kd = 0.26f: Tăng lực hãm vi phân để dập dao động quán tính khi qua 0 */
    ctrl->inner_params.integral_min = BALANCE_INNER_INTEGRAL_MIN;
    ctrl->inner_params.integral_max = BALANCE_INNER_INTEGRAL_MAX;

    /* 2. Tham số mặc định cho Vòng ngoài (Speed PI Loop - 20Hz) */
    /* Khóa chặt vòng tốc độ (Kp=0, Ki=0) để xe tập trung tự cân bằng tại chỗ, chống giật lật */
    ctrl->outer_params.Kp           = 0.0f;
    ctrl->outer_params.Ki           = 0.0f;
    ctrl->outer_params.integral_min = BALANCE_OUTER_INTEGRAL_MIN;
    ctrl->outer_params.integral_max = BALANCE_OUTER_INTEGRAL_MAX;

    /* 3. Xóa sạch trạng thái Runtime */
    ctrl->state.pitch_angle        = 0.0f;
    ctrl->state.gyro_pitch_rate    = 0.0f;
    ctrl->state.pitch_zero_offset  = 0.0f;
    ctrl->state.pitch_target       = 0.0f;
    ctrl->state.error_angle        = 0.0f;
    ctrl->state.angle_integral     = 0.0f;
    ctrl->state.base_pwm           = 0.0f;

    ctrl->state.measured_speed     = 0.0f;
    ctrl->state.target_speed       = 0.0f;
    ctrl->state.error_speed        = 0.0f;
    ctrl->state.speed_integral     = 0.0f;
    ctrl->state.pitch_target_raw   = 0.0f;

    ctrl->state.turn_pwm           = 0.0f;
    ctrl->state.pwm_left           = 0.0f;
    ctrl->state.pwm_right          = 0.0f;
    ctrl->state.motor_cmd_left     = 0;
    ctrl->state.motor_cmd_right    = 0;

    ctrl->state.is_emergency_stop  = false;
    ctrl->state.outer_loop_divider = 0U;
}

/**
  * @brief  Cài đặt thông số PID vòng trong (Balance PD/PID).
  */
void BalanceController_SetInnerGains(BalanceController_t *ctrl, float kp, float ki, float kd)
{
    if (ctrl == NULL)
    {
        return;
    }
    ctrl->inner_params.Kp = kp;
    ctrl->inner_params.Ki = ki;
    ctrl->inner_params.Kd = kd;
}

/**
  * @brief  Cài đặt thông số PI vòng ngoài (Speed PI).
  */
void BalanceController_SetOuterGains(BalanceController_t *ctrl, float kp, float ki)
{
    if (ctrl == NULL)
    {
        return;
    }
    ctrl->outer_params.Kp = kp;
    ctrl->outer_params.Ki = ki;
}

/**
  * @brief  Cài đặt điểm cân bằng cơ khí (Mechanical zero-point offset).
  */
void BalanceController_SetZeroOffset(BalanceController_t *ctrl, float offset_deg)
{
    if (ctrl == NULL)
    {
        return;
    }
    /* Giới hạn an toàn ±10 độ chống lật xe */
    ctrl->state.pitch_zero_offset = Balance_Constrain(offset_deg, -10.0f, 10.0f);
}

/**
  * @brief  Lấy điểm cân bằng cơ khí hiện tại.
  */
float BalanceController_GetZeroOffset(const BalanceController_t *ctrl)
{
    if (ctrl == NULL)
    {
        return 0.0f;
    }
    return ctrl->state.pitch_zero_offset;
}

/**
  * @brief  Đặt vận tốc mục tiêu (tiến/lùi) cho xe.
  */
void BalanceController_SetTargetSpeed(BalanceController_t *ctrl, float target_speed)
{
    if (ctrl == NULL)
    {
        return;
    }
    ctrl->state.target_speed = target_speed;
}

/**
  * @brief  Đặt độ lệch PWM vi sai để điều hướng rẽ trái/phải.
  */
void BalanceController_SetTurnPwm(BalanceController_t *ctrl, float turn_pwm)
{
    if (ctrl == NULL)
    {
        return;
    }
    /* Giới hạn độ lệch rẽ tối đa ±80 PWM để không lấn át khâu cân bằng */
    ctrl->state.turn_pwm = Balance_Constrain(turn_pwm, -80.0f, 80.0f);
}

/**
  * @brief  Xóa toàn bộ các bộ tích phân (Anti-windup reset khi dừng hoặc ngã).
  */
void BalanceController_ResetIntegrals(BalanceController_t *ctrl)
{
    if (ctrl == NULL)
    {
        return;
    }
    ctrl->state.angle_integral = 0.0f;
    ctrl->state.speed_integral = 0.0f;
}

/**
  * @brief  Thực thi 1 chu kỳ hoàn chỉnh của thuật toán Cascaded Double-Loop PID (200Hz).
  */
void BalanceController_Step(BalanceController_t *ctrl,
                            float pitch_angle,
                            float gyro_pitch_rate,
                            float speed_left,
                            float speed_right,
                            float dt_sec)
{
    if (ctrl == NULL)
    {
        return;
    }

    /* Kiểm tra phòng thủ chu kỳ lấy mẫu */
    if ((dt_sec <= 0.0f) || (dt_sec > 0.05f))
    {
        dt_sec = BALANCE_INNER_DT_DEFAULT_SEC;
    }

    /* Nhận trực tiếp trạng thái góc nghiêng sau lọc và tốc độ góc từ module MPU */
    ctrl->state.pitch_angle     = pitch_angle;
    ctrl->state.gyro_pitch_rate = gyro_pitch_rate;

    /* 1. Cờ an toàn ngã xe (Fall-Down Cut-Off Check: |pitch| > 45 độ) */
    if (fabsf(ctrl->state.pitch_angle) > BALANCE_FALL_LIMIT_DEG)
    {
        ctrl->state.is_emergency_stop = true;
        ctrl->state.base_pwm          = 0.0f;
        ctrl->state.pwm_left          = 0.0f;
        ctrl->state.pwm_right         = 0.0f;
        ctrl->state.motor_cmd_left    = 0;
        ctrl->state.motor_cmd_right   = 0;
        ctrl->state.pitch_target      = 0.0f;
        BalanceController_ResetIntegrals(ctrl);
        return;
    }

    /* Nếu đang ở trạng thái ngã, kiểm tra xe đã được dựng thẳng lại chưa (ngưỡng ±5 độ) */
    if (ctrl->state.is_emergency_stop)
    {
        if (fabsf(ctrl->state.pitch_angle) <= BALANCE_REARM_LIMIT_DEG)
        {
            ctrl->state.is_emergency_stop = false;
            ctrl->state.motor_cmd_left    = 0;
            ctrl->state.motor_cmd_right   = 0;
            BalanceController_ResetIntegrals(ctrl);
        }
        else
        {
            ctrl->state.base_pwm        = 0.0f;
            ctrl->state.pwm_left        = 0.0f;
            ctrl->state.pwm_right       = 0.0f;
            ctrl->state.motor_cmd_left  = 0;
            ctrl->state.motor_cmd_right = 0;
            return;
        }
    }

    /* 2. Vòng lặp ngoài (Outer Loop / Speed PI - Chạy 20Hz qua bộ chia tần 10) */
    ctrl->state.outer_loop_divider++;
    if (ctrl->state.outer_loop_divider >= BALANCE_OUTER_DIVIDER)
    {
        ctrl->state.outer_loop_divider = 0U;

        /* Tính vận tốc trung bình 2 bánh. Sử dụng trực tiếp tín hiệu đã lọc chuẩn
         * qua SimpleFOC LPF (25Hz) từ module Encoder, loại bỏ hoàn toàn bộ lọc
         * trung bình trượt thứ hai để triệt tiêu trễ pha. */
        ctrl->state.measured_speed = 0.5f * (speed_left + speed_right);

        /* error_speed = measured_speed - target_speed */
        ctrl->state.error_speed = ctrl->state.measured_speed - ctrl->state.target_speed;

        /* Tích phân vận tốc kèm giới hạn Anti-windup */
        float dt_outer = dt_sec * (float)BALANCE_OUTER_DIVIDER;
        ctrl->state.speed_integral += ctrl->state.error_speed * dt_outer;
        ctrl->state.speed_integral = Balance_Constrain(ctrl->state.speed_integral,
                                                       ctrl->outer_params.integral_min,
                                                       ctrl->outer_params.integral_max);

        /* pitch_target_raw = Kp_outer * error_speed + Ki_outer * speed_integral */
        ctrl->state.pitch_target_raw = (ctrl->outer_params.Kp * ctrl->state.error_speed)
                                     + (ctrl->outer_params.Ki * ctrl->state.speed_integral);

        /* BẮT BUỘC AN TOÀN (Angle Clamping): Giới hạn nghiêm ngặt [-7.0 độ, +7.0 độ] để chống lật xe */
        ctrl->state.pitch_target = Balance_Constrain(ctrl->state.pitch_target_raw,
                                                     BALANCE_PITCH_TARGET_MIN_DEG,
                                                     BALANCE_PITCH_TARGET_MAX_DEG);
    }

    /* 3. Vòng lặp trong (Inner Loop / Balance PD - Chạy 200Hz / dt = 5ms) */
    /* error_angle = (pitch_angle - pitch_zero_offset) - pitch_target */
    ctrl->state.error_angle = (ctrl->state.pitch_angle - ctrl->state.pitch_zero_offset) - ctrl->state.pitch_target;

    /* Khâu tỉ lệ P */
    float p_term = ctrl->inner_params.Kp * ctrl->state.error_angle;

    /* Khâu vi phân D: Lấy trực tiếp từ tốc độ góc Gyroscope (gyro_pitch_rate) */
    float d_term = ctrl->inner_params.Kd * gyro_pitch_rate;

    /* Khâu tích phân I (Tùy chọn, có giới hạn Integral Clamping) */
    float i_term = 0.0f;
    if (fabsf(ctrl->inner_params.Ki) > 1e-6f)
    {
        ctrl->state.angle_integral += ctrl->state.error_angle * dt_sec;
        ctrl->state.angle_integral = Balance_Constrain(ctrl->state.angle_integral,
                                                       ctrl->inner_params.integral_min,
                                                       ctrl->inner_params.integral_max);
        i_term = ctrl->inner_params.Ki * ctrl->state.angle_integral;
    }

    /* base_pwm = P + D + I */
    ctrl->state.base_pwm = p_term + d_term + i_term;
    ctrl->state.base_pwm = Balance_Constrain(ctrl->state.base_pwm, BALANCE_PWM_MIN, BALANCE_PWM_MAX);

    /* 4. Khâu trộn công suất Động cơ (Motor Mixing) */
    /* PWM_Left = base_pwm + turn_pwm */
    ctrl->state.pwm_left  = ctrl->state.base_pwm + ctrl->state.turn_pwm;
    /* PWM_Right = base_pwm - turn_pwm */
    ctrl->state.pwm_right = ctrl->state.base_pwm - ctrl->state.turn_pwm;

    /* Giới hạn PWM cuối cùng trong khoảng [-255, 255] */
    ctrl->state.pwm_left  = Balance_Constrain(ctrl->state.pwm_left,  BALANCE_PWM_MIN, BALANCE_PWM_MAX);
    ctrl->state.pwm_right = Balance_Constrain(ctrl->state.pwm_right, BALANCE_PWM_MIN, BALANCE_PWM_MAX);

    /* 5. Ánh xạ sang dải điều khiển driver L298N [-1000, 1000] (ARR = 999) */
    int16_t raw_cmd_left  = (int16_t)((ctrl->state.pwm_left  * BALANCE_MOTOR_DRIVER_MAX_TICKS) / BALANCE_PWM_MAX);
    int16_t raw_cmd_right = (int16_t)((ctrl->state.pwm_right * BALANCE_MOTOR_DRIVER_MAX_TICKS) / BALANCE_PWM_MAX);

    /* 5.1 Khâu bù vùng chết ma sát mềm (Soft Linear Deadband Compensation) */
    /* Triệt tiêu hiện tượng đá giật lố (overshoot) qua điểm 0.
     * Khi |error| <= 0.35 độ: Không bù (Deadband = 0) giúp xe đứng yên phắc tại điểm mốc.
     * Khi 0.35 độ < |error| < 1.20 độ: Bù tăng dần tuyến tính từ 0 đến 120 ticks.
     * Khi |error| >= 1.20 độ: Bù 100% (120 ticks) để thắng hoàn toàn ma sát tĩnh của L298N.
     */
    float error_abs = fabsf(ctrl->state.error_angle);
    int16_t dynamic_deadband = 0;

    if (error_abs > BALANCE_ANGLE_DEADZONE_DEG)
    {
        float ramp_scale = (error_abs - BALANCE_ANGLE_DEADZONE_DEG) /
                           (BALANCE_DEADBAND_RAMP_DEG - BALANCE_ANGLE_DEADZONE_DEG);
        if (ramp_scale > 1.0f)
        {
            ramp_scale = 1.0f;
        }
        dynamic_deadband = (int16_t)(ramp_scale * (float)BALANCE_MOTOR_DEADBAND_TICKS);
    }

    int16_t target_cmd_left = 0;
    if (raw_cmd_left > 0)
    {
        target_cmd_left = raw_cmd_left + dynamic_deadband;
    }
    else if (raw_cmd_left < 0)
    {
        target_cmd_left = raw_cmd_left - dynamic_deadband;
    }

    int16_t target_cmd_right = 0;
    if (raw_cmd_right > 0)
    {
        target_cmd_right = raw_cmd_right + dynamic_deadband;
    }
    else if (raw_cmd_right < 0)
    {
        target_cmd_right = raw_cmd_right - dynamic_deadband;
    }

    /* 6. Giới hạn công suất tối đa (Power Cap: ±650 ticks = 65% công suất) */
    if (target_cmd_left > BALANCE_MOTOR_CMD_MAX)
    {
        target_cmd_left = BALANCE_MOTOR_CMD_MAX;
    }
    else if (target_cmd_left < -BALANCE_MOTOR_CMD_MAX)
    {
        target_cmd_left = -BALANCE_MOTOR_CMD_MAX;
    }
    else
    {
        /* In valid range */
    }

    if (target_cmd_right > BALANCE_MOTOR_CMD_MAX)
    {
        target_cmd_right = BALANCE_MOTOR_CMD_MAX;
    }
    else if (target_cmd_right < -BALANCE_MOTOR_CMD_MAX)
    {
        target_cmd_right = -BALANCE_MOTOR_CMD_MAX;
    }
    else
    {
        /* In valid range */
    }

    /* 7. Bộ giới hạn tốc độ biến thiên (Slew Rate Limiter) */
#if (defined(BALANCE_SLEW_RATE_ENABLE) && (BALANCE_SLEW_RATE_ENABLE == 1U))
    int16_t delta_l = target_cmd_left - ctrl->state.motor_cmd_left;
    if (delta_l > BALANCE_SLEW_RATE_MAX_TICKS)
    {
        ctrl->state.motor_cmd_left += BALANCE_SLEW_RATE_MAX_TICKS;
    }
    else if (delta_l < -BALANCE_SLEW_RATE_MAX_TICKS)
    {
        ctrl->state.motor_cmd_left -= BALANCE_SLEW_RATE_MAX_TICKS;
    }
    else
    {
        ctrl->state.motor_cmd_left = target_cmd_left;
    }

    int16_t delta_r = target_cmd_right - ctrl->state.motor_cmd_right;
    if (delta_r > BALANCE_SLEW_RATE_MAX_TICKS)
    {
        ctrl->state.motor_cmd_right += BALANCE_SLEW_RATE_MAX_TICKS;
    }
    else if (delta_r < -BALANCE_SLEW_RATE_MAX_TICKS)
    {
        ctrl->state.motor_cmd_right -= BALANCE_SLEW_RATE_MAX_TICKS;
    }
    else
    {
        ctrl->state.motor_cmd_right = target_cmd_right;
    }
#else
    /* Bypass Slew Rate Limiter: Bơm xung tức thời (Step Response) để triệt tiêu 25ms trễ leo dốc */
    ctrl->state.motor_cmd_left  = target_cmd_left;
    ctrl->state.motor_cmd_right = target_cmd_right;
#endif
}
