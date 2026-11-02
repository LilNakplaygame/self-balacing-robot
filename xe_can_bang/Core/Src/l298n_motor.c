/**
  ******************************************************************************
  * @file           : l298n_motor.c
  * @brief          : Driver implementation for L298N Dual Full-Bridge.
  *                   Target MCU: STM32F103C8T6 (72MHz).
  *                   Standards : MISRA C:2012, Barr Group Embedded C.
  ******************************************************************************
  */

/* Includes ------------------------------------------------------------------*/
#include "l298n_motor.h"

/* Private Variables ---------------------------------------------------------*/

/**
 * @brief Static pointer to Timer handle used for PWM generation.
 */
static TIM_HandleTypeDef *s_htim_motor = NULL;

/**
 * @brief Static driver handles for Motor 1 and Motor 2.
 * Allocated statically at compile-time (Zero-Allocation policy).
 */
static Motor_Handle_t s_motors[MOTOR_COUNT];

/**
 * @brief Initialization flag to prevent execution prior to Motor_Init.
 */
static bool s_is_initialized = false;

/* Private Function Prototypes -----------------------------------------------*/
static void Motor_GPIO_Config(void);
static void Motor_ApplySpeed(Motor_ID_t id, int16_t speed);

/* Public Functions Implementation -------------------------------------------*/

/**
 * @brief  Khởi tạo driver L298N: Cấu hình GPIO điều khiển hướng (PB12-PB15) và khởi động PWM TIM4 (PB8, PB9).
 * @param  htim: Con trỏ tới TIM_HandleTypeDef điều khiển PWM (TIM4).
 * @retval HAL_OK nếu khởi tạo thành công, HAL_ERROR nếu tham số không hợp lệ.
 */
HAL_StatusTypeDef Motor_Init(TIM_HandleTypeDef *htim)
{
    if (htim == NULL)
    {
        return HAL_ERROR;
    }

    s_htim_motor = htim;

    /* Initialize Motor 1 (Left / Bánh 1) data */
    s_motors[MOTOR_1].inA_Port      = MOTOR1_IN1_PORT;
    s_motors[MOTOR_1].inA_Pin       = MOTOR1_IN1_PIN;
    s_motors[MOTOR_1].inB_Port      = MOTOR1_IN2_PORT;
    s_motors[MOTOR_1].inB_Pin       = MOTOR1_IN2_PIN;
    s_motors[MOTOR_1].pwm_channel   = MOTOR1_PWM_CHANNEL;
    s_motors[MOTOR_1].is_inverted   = false;
    s_motors[MOTOR_1].state         = MOTOR_STATE_COAST;
    s_motors[MOTOR_1].current_speed = 0;

    /* Initialize Motor 2 (Right / Bánh 2) data */
    s_motors[MOTOR_2].inA_Port      = MOTOR2_IN3_PORT;
    s_motors[MOTOR_2].inA_Pin       = MOTOR2_IN3_PIN;
    s_motors[MOTOR_2].inB_Port      = MOTOR2_IN4_PORT;
    s_motors[MOTOR_2].inB_Pin       = MOTOR2_IN4_PIN;
    s_motors[MOTOR_2].pwm_channel   = MOTOR2_PWM_CHANNEL;
    s_motors[MOTOR_2].is_inverted   = false;
    s_motors[MOTOR_2].state         = MOTOR_STATE_COAST;
    s_motors[MOTOR_2].current_speed = 0;

    /* Configure GPIO Hardware Pins (Direction Pins + PWM Alternate Function Pins) */
    Motor_GPIO_Config();

    /* Start PWM Channels on Timer */
    if (HAL_TIM_PWM_Start(s_htim_motor, MOTOR1_PWM_CHANNEL) != HAL_OK)
    {
        return HAL_ERROR;
    }

    if (HAL_TIM_PWM_Start(s_htim_motor, MOTOR2_PWM_CHANNEL) != HAL_OK)
    {
        return HAL_ERROR;
    }

    /* Reset Compare Registers to 0 (0% Duty Cycle) */
    __HAL_TIM_SET_COMPARE(s_htim_motor, MOTOR1_PWM_CHANNEL, 0U);
    __HAL_TIM_SET_COMPARE(s_htim_motor, MOTOR2_PWM_CHANNEL, 0U);

    s_is_initialized = true;

    return HAL_OK;
}

/**
 * @brief  Cấu hình GPIO nội bộ cho các chân điều khiển IN1-IN4 và ENA-ENB.
 */
static void Motor_GPIO_Config(void)
{
    GPIO_InitTypeDef GPIO_InitStruct = {0};

    /* Enable GPIOB and TIM4 Clock */
    __HAL_RCC_GPIOB_CLK_ENABLE();
    __HAL_RCC_TIM4_CLK_ENABLE();

    /* 1. Configure Direction Pins: PB12 (IN1), PB13 (IN2), PB14 (IN3), PB15 (IN4) */
    HAL_GPIO_WritePin(GPIOB, MOTOR1_IN1_PIN | MOTOR1_IN2_PIN | MOTOR2_IN3_PIN | MOTOR2_IN4_PIN, GPIO_PIN_RESET);

    GPIO_InitStruct.Pin   = MOTOR1_IN1_PIN | MOTOR1_IN2_PIN | MOTOR2_IN3_PIN | MOTOR2_IN4_PIN;
    GPIO_InitStruct.Mode  = GPIO_MODE_OUTPUT_PP;
    GPIO_InitStruct.Pull  = GPIO_NOPULL;
    GPIO_InitStruct.Speed = GPIO_SPEED_FREQ_HIGH;
    HAL_GPIO_Init(GPIOB, &GPIO_InitStruct);

    /* 2. Configure PWM Pins as Alternate Function Push-Pull: PB8 (TIM4_CH3), PB9 (TIM4_CH4) */
    GPIO_InitStruct.Pin   = MOTOR1_ENA_PIN | MOTOR2_ENB_PIN;
    GPIO_InitStruct.Mode  = GPIO_MODE_AF_PP;
    GPIO_InitStruct.Pull  = GPIO_NOPULL;
    GPIO_InitStruct.Speed = GPIO_SPEED_FREQ_HIGH;
    HAL_GPIO_Init(GPIOB, &GPIO_InitStruct);
}

/**
 * @brief  Hàm nội bộ áp dụng giá trị tốc độ và cấu hình chân H-Bridge.
 * @param  id: Định danh động cơ.
 * @param  speed: Tốc độ sau khi đã xử lý đảo chiều [-1000, 1000].
 */
static void Motor_ApplySpeed(Motor_ID_t id, int16_t speed)
{
    uint32_t duty_ticks = 0U;

    if (speed > 0)
    {
        /* Chiều quay Tiến (Forward): IN_A = HIGH, IN_B = LOW */
        duty_ticks = (uint32_t)speed;
        HAL_GPIO_WritePin(s_motors[id].inA_Port, s_motors[id].inA_Pin, GPIO_PIN_SET);
        HAL_GPIO_WritePin(s_motors[id].inB_Port, s_motors[id].inB_Pin, GPIO_PIN_RESET);
        s_motors[id].state = MOTOR_STATE_FORWARD;
    }
    else if (speed < 0)
    {
        /* Chiều quay Lùi (Reverse): IN_A = LOW, IN_B = HIGH */
        duty_ticks = (uint32_t)(-speed);
        HAL_GPIO_WritePin(s_motors[id].inA_Port, s_motors[id].inA_Pin, GPIO_PIN_RESET);
        HAL_GPIO_WritePin(s_motors[id].inB_Port, s_motors[id].inB_Pin, GPIO_PIN_SET);
        s_motors[id].state = MOTOR_STATE_REVERSE;
    }
    else
    {
        /* Tốc độ 0: Thả trôi / Ngắt công suất (Coast) */
        duty_ticks = 0U;
        HAL_GPIO_WritePin(s_motors[id].inA_Port, s_motors[id].inA_Pin, GPIO_PIN_RESET);
        HAL_GPIO_WritePin(s_motors[id].inB_Port, s_motors[id].inB_Pin, GPIO_PIN_RESET);
        s_motors[id].state = MOTOR_STATE_COAST;
    }

    /* Đảm bảo duty_ticks không vượt quá chu kỳ ARR */
    if (duty_ticks > MOTOR_PWM_PERIOD_TICKS)
    {
        duty_ticks = MOTOR_PWM_PERIOD_TICKS;
    }

    /* Ghi trực tiếp giá trị vào thanh ghi CCR của Timer (Atomic Write) */
    __HAL_TIM_SET_COMPARE(s_htim_motor, s_motors[id].pwm_channel, duty_ticks);
}

/**
 * @brief  Điều khiển tốc độ và chiều quay cho 1 động cơ.
 */
HAL_StatusTypeDef Motor_SetSpeed(Motor_ID_t id, int16_t speed)
{
    if ((!s_is_initialized) || (id >= MOTOR_COUNT) || (s_htim_motor == NULL))
    {
        return HAL_ERROR;
    }

    /* Giới hạn dải tốc độ đầu vào (Clamping) */
    if (speed > MOTOR_MAX_SPEED_TICKS)
    {
        speed = MOTOR_MAX_SPEED_TICKS;
    }
    else if (speed < MOTOR_MIN_SPEED_TICKS)
    {
        speed = MOTOR_MIN_SPEED_TICKS;
    }
    else
    {
        /* Giữ nguyên trong dải hợp lệ */
    }

    s_motors[id].current_speed = speed;

    /* Áp dụng cờ đảo cực tính nếu được cấu hình */
    int16_t effective_speed = speed;
    if (s_motors[id].is_inverted)
    {
        effective_speed = (int16_t)(-effective_speed);
    }

    Motor_ApplySpeed(id, effective_speed);

    return HAL_OK;
}

/**
 * @brief  Điều khiển đồng thời 2 động cơ (Primary API cho vòng lặp PID xe cân bằng).
 */
HAL_StatusTypeDef Motor_SetSpeedBoth(int16_t speed_left, int16_t speed_right)
{
    HAL_StatusTypeDef status1 = Motor_SetSpeed(MOTOR_1, speed_left);
    HAL_StatusTypeDef status2 = Motor_SetSpeed(MOTOR_2, speed_right);

    if ((status1 != HAL_OK) || (status2 != HAL_OK))
    {
        return HAL_ERROR;
    }

    return HAL_OK;
}

/**
 * @brief  Hãm chủ động động cơ (Active Dynamic Brake).
 *         Datasheet L298: Khi C = D = HIGH và Ven = HIGH, tạo đường dẫn hãm động lực tức thì.
 */
HAL_StatusTypeDef Motor_Brake(Motor_ID_t id)
{
    if ((!s_is_initialized) || (id >= MOTOR_COUNT) || (s_htim_motor == NULL))
    {
        return HAL_ERROR;
    }

    /* Đưa cả 2 chân về HIGH để ngắn mạch động cơ qua cầu trên (Fast Brake) */
    HAL_GPIO_WritePin(s_motors[id].inA_Port, s_motors[id].inA_Pin, GPIO_PIN_SET);
    HAL_GPIO_WritePin(s_motors[id].inB_Port, s_motors[id].inB_Pin, GPIO_PIN_SET);

    /* Cấp PWM 100% để dẫn cầu */
    __HAL_TIM_SET_COMPARE(s_htim_motor, s_motors[id].pwm_channel, MOTOR_PWM_PERIOD_TICKS);

    s_motors[id].state = MOTOR_STATE_BRAKE;
    s_motors[id].current_speed = 0;

    return HAL_OK;
}

/**
 * @brief  Ngắt xung thả trôi tự do (Free-running coast stop).
 */
HAL_StatusTypeDef Motor_Stop(Motor_ID_t id)
{
    if ((!s_is_initialized) || (id >= MOTOR_COUNT) || (s_htim_motor == NULL))
    {
        return HAL_ERROR;
    }

    HAL_GPIO_WritePin(s_motors[id].inA_Port, s_motors[id].inA_Pin, GPIO_PIN_RESET);
    HAL_GPIO_WritePin(s_motors[id].inB_Port, s_motors[id].inB_Pin, GPIO_PIN_RESET);

    __HAL_TIM_SET_COMPARE(s_htim_motor, s_motors[id].pwm_channel, 0U);

    s_motors[id].state = MOTOR_STATE_COAST;
    s_motors[id].current_speed = 0;

    return HAL_OK;
}

/**
 * @brief  Dừng khẩn cấp toàn bộ hệ thống (Emergency Stop).
 */
void Motor_EmergencyStop(void)
{
    (void)Motor_Stop(MOTOR_1);
    (void)Motor_Stop(MOTOR_2);
}

/**
 * @brief  Đảo cực tính chiều quay phần mềm cho động cơ.
 */
void Motor_SetInverted(Motor_ID_t id, bool inverted)
{
    if (id < MOTOR_COUNT)
    {
        s_motors[id].is_inverted = inverted;
    }
}

/**
 * @brief  Lấy trạng thái hoạt động hiện tại của động cơ.
 */
Motor_State_t Motor_GetState(Motor_ID_t id)
{
    if (id < MOTOR_COUNT)
    {
        return s_motors[id].state;
    }
    return MOTOR_STATE_COAST;
}

/**
 * @brief  Lấy tốc độ hiện tại của động cơ.
 */
int16_t Motor_GetSpeed(Motor_ID_t id)
{
    if (id < MOTOR_COUNT)
    {
        return s_motors[id].current_speed;
    }
    return 0;
}
