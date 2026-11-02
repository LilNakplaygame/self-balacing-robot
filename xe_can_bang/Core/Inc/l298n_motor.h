/**
  ******************************************************************************
  * @file           : l298n_motor.h
  * @brief          : Driver header for L298N Dual Full-Bridge Motor Controller.
  *                   Target MCU: STM32F103C8T6 (72MHz).
  *                   Standards : MISRA C:2012, Barr Group Embedded C.
  ******************************************************************************
  * @attention
  *
  * Hardware Connections:
  * Motor 1 (Left / Bánh 1):
  *   - ENA (PWM) : PB8  -> TIM4_CH3
  *   - IN1 (DIR) : PB12 -> GPIO Output Push-Pull
  *   - IN2 (DIR) : PB13 -> GPIO Output Push-Pull
  *
  * Motor 2 (Right / Bánh 2):
  *   - ENB (PWM) : PB9  -> TIM4_CH4
  *   - IN3 (DIR) : PB14 -> GPIO Output Push-Pull
  *   - IN4 (DIR) : PB15 -> GPIO Output Push-Pull
  *
  ******************************************************************************
  */

#ifndef L298N_MOTOR_H
#define L298N_MOTOR_H

#ifdef __cplusplus
extern "C" {
#endif

/* Includes ------------------------------------------------------------------*/
#include "stm32f1xx_hal.h"
#include <stdint.h>
#include <stdbool.h>

/* Exported Constants & Macros -----------------------------------------------*/

/**
 * @brief PWM Resolution and Command Limits.
 * With TIM4 Clock = 72MHz, PSC = 3, ARR = 999:
 * PWM Frequency = 72MHz / ((3 + 1) * (999 + 1)) = 18kHz.
 * Dải điều khiển tốc độ: -1000 đến +1000 (0.1% mỗi tick).
 */
#define MOTOR_PWM_PERIOD_TICKS          ((uint32_t)1000U)
#define MOTOR_MAX_SPEED_TICKS           ((int16_t)1000)
#define MOTOR_MIN_SPEED_TICKS           ((int16_t)-1000)

/* Motor 1 Pin Configuration (Left Wheel / Bánh 1) */
#ifndef MOTOR1_ENA_PIN
#define MOTOR1_ENA_PIN                  GPIO_PIN_8
#define MOTOR1_ENA_PORT                 GPIOB
#define MOTOR1_PWM_CHANNEL              TIM_CHANNEL_3
#endif

#ifndef MOTOR1_IN1_PIN
#define MOTOR1_IN1_PIN                  GPIO_PIN_12
#define MOTOR1_IN1_PORT                 GPIOB
#endif

#ifndef MOTOR1_IN2_PIN
#define MOTOR1_IN2_PIN                  GPIO_PIN_13
#define MOTOR1_IN2_PORT                 GPIOB
#endif

/* Motor 2 Pin Configuration (Right Wheel / Bánh 2) */
#ifndef MOTOR2_ENB_PIN
#define MOTOR2_ENB_PIN                  GPIO_PIN_9
#define MOTOR2_ENB_PORT                 GPIOB
#define MOTOR2_PWM_CHANNEL              TIM_CHANNEL_4
#endif

#ifndef MOTOR2_IN3_PIN
#define MOTOR2_IN3_PIN                  GPIO_PIN_14
#define MOTOR2_IN3_PORT                 GPIOB
#endif

#ifndef MOTOR2_IN4_PIN
#define MOTOR2_IN4_PIN                  GPIO_PIN_15
#define MOTOR2_IN4_PORT                 GPIOB
#endif

/* Exported Types ------------------------------------------------------------*/

/**
 * @brief Motor identification enumeration.
 */
typedef enum
{
    MOTOR_1 = 0U,   /*!< Bánh 1 (Left Motor)  - ENA: PB8 (TIM4_CH3), IN1: PB12, IN2: PB13 */
    MOTOR_2 = 1U,   /*!< Bánh 2 (Right Motor) - ENB: PB9 (TIM4_CH4), IN3: PB14, IN4: PB15 */
    MOTOR_COUNT = 2U
} Motor_ID_t;

/**
 * @brief Motor operating state enumeration.
 */
typedef enum
{
    MOTOR_STATE_COAST   = 0U, /*!< Free-running stop (PWM = 0, High Impedance) */
    MOTOR_STATE_FORWARD = 1U, /*!< Rotating Forward */
    MOTOR_STATE_REVERSE = 2U, /*!< Rotating Reverse */
    MOTOR_STATE_BRAKE   = 3U  /*!< Active Dynamic Brake (Motor leads clamped) */
} Motor_State_t;

/**
 * @brief Motor channel handle structure.
 */
typedef struct
{
    GPIO_TypeDef   *inA_Port;       /*!< GPIO Port for Direction Pin A (IN1 / IN3) */
    uint16_t        inA_Pin;        /*!< GPIO Pin for Direction Pin A (IN1 / IN3) */
    GPIO_TypeDef   *inB_Port;       /*!< GPIO Port for Direction Pin B (IN2 / IN4) */
    uint16_t        inB_Pin;        /*!< GPIO Pin for Direction Pin B (IN2 / IN4) */
    uint32_t        pwm_channel;    /*!< TIM PWM Channel (TIM_CHANNEL_3 / TIM_CHANNEL_4) */
    bool            is_inverted;    /*!< Polarity inversion flag for mechanical symmetry */
    Motor_State_t   state;          /*!< Current operational state */
    int16_t         current_speed;  /*!< Commanded speed value [-1000, 1000] */
} Motor_Handle_t;

/* Exported Functions Prototypes ---------------------------------------------*/

/**
 * @brief  Khởi tạo driver L298N: Cấu hình GPIO điều khiển hướng (PB12-PB15) và khởi động PWM TIM4 (PB8, PB9).
 * @param  htim: Con trỏ tới TIM_HandleTypeDef điều khiển PWM (TIM4).
 * @retval HAL_OK nếu khởi tạo thành công, HAL_ERROR nếu tham số không hợp lệ.
 */
HAL_StatusTypeDef Motor_Init(TIM_HandleTypeDef *htim);

/**
 * @brief  Điều khiển tốc độ và chiều quay cho 1 động cơ.
 * @param  id: Định danh động cơ (MOTOR_1 hoặc MOTOR_2).
 * @param  speed: Tốc độ mục tiêu từ -1000 (Lùi tối đa) đến +1000 (Tiến tối đa).
 *                speed == 0 sẽ đưa động cơ về trạng thái COAST hoặc BRAKE.
 * @retval HAL_OK nếu hợp lệ, HAL_ERROR nếu ID không hợp lệ hoặc driver chưa khởi tạo.
 */
HAL_StatusTypeDef Motor_SetSpeed(Motor_ID_t id, int16_t speed);

/**
 * @brief  Điều khiển đồng thời 2 động cơ (Hàm trọng tâm cho vòng lặp cân bằng PID).
 * @param  speed_left: Tốc độ động cơ trái (MOTOR_1) từ -1000 đến +1000.
 * @param  speed_right: Tốc độ động cơ phải (MOTOR_2) từ -1000 đến +1000.
 * @retval HAL_OK nếu thành công, HAL_ERROR nếu driver chưa sẵn sàng.
 */
HAL_StatusTypeDef Motor_SetSpeedBoth(int16_t speed_left, int16_t speed_right);

/**
 * @brief  Hãm chủ động động cơ (Active Dynamic Brake - triệt tiêu quán tính nhanh).
 * @param  id: Định danh động cơ (MOTOR_1 hoặc MOTOR_2).
 * @retval HAL_OK nếu thành công, HAL_ERROR nếu sai ID.
 */
HAL_StatusTypeDef Motor_Brake(Motor_ID_t id);

/**
 * @brief  Ngắt xung thả trôi tự do (Free-running coast stop).
 * @param  id: Định danh động cơ (MOTOR_1 hoặc MOTOR_2).
 * @retval HAL_OK nếu thành công, HAL_ERROR nếu sai ID.
 */
HAL_StatusTypeDef Motor_Stop(Motor_ID_t id);

/**
 * @brief  Dừng khẩn cấp toàn bộ hệ thống (Emergency Stop).
 *         Ngắt toàn bộ công suất và đưa cả 2 động cơ về trạng thái hãm an toàn.
 */
void Motor_EmergencyStop(void);

/**
 * @brief  Đảo cực tính chiều quay phần mềm cho động cơ (thuận tiện căn chỉnh robot).
 * @param  id: Định danh động cơ (MOTOR_1 hoặc MOTOR_2).
 * @param  inverted: true nếu cần đảo chiều, false nếu giữ nguyên.
 */
void Motor_SetInverted(Motor_ID_t id, bool inverted);

/**
 * @brief  Lấy trạng thái hoạt động hiện tại của động cơ.
 * @param  id: Định danh động cơ.
 * @retval Motor_State_t: Trạng thái hiện thời.
 */
Motor_State_t Motor_GetState(Motor_ID_t id);

/**
 * @brief  Lấy tốc độ hiện tại của động cơ.
 * @param  id: Định danh động cơ.
 * @retval int16_t: Giá trị tốc độ [-1000, 1000].
 */
int16_t Motor_GetSpeed(Motor_ID_t id);

#ifdef __cplusplus
}
#endif

#endif /* L298N_MOTOR_H */
