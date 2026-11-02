/**
  ******************************************************************************
  * @file           : encoder.h
  * @brief          : Driver header for Quadrature Optical/Magnetic Encoders.
  *                   Target Motor: JGB37-520 (12V 333RPM, Gearbox 30:1, 11 PPR).
  *                   Target MCU  : STM32F103C8T6 (TIM2, TIM3 in Encoder Mode TI12).
  *                   Standards   : MISRA C:2012, Barr Group Embedded C.
  ******************************************************************************
  * @attention
  *
  * Pinout Mapping:
  * Encoder 1 (Motor 1 - Left Wheel / Bánh Trái):
  *   - Phase A (Yellow) : PA0 (TIM2_CH1)
  *   - Phase B (Green)  : PA1 (TIM2_CH2)
  *   - VCC     (Blue)   : 3.3V - 5V
  *   - GND     (Black)  : GND
  *
  * Encoder 2 (Motor 2 - Right Wheel / Bánh Phải):
  *   - Phase A (Yellow) : PA6 (TIM3_CH1)
  *   - Phase B (Green)  : PA7 (TIM3_CH2)
  *   - VCC     (Blue)   : 3.3V - 5V
  *   - GND     (Black)  : GND
  *
  ******************************************************************************
  */

#ifndef ENCODER_H
#define ENCODER_H

#ifdef __cplusplus
extern "C" {
#endif

/* Includes ------------------------------------------------------------------*/
#include "stm32f1xx_hal.h"
#include <stdint.h>
#include <stdbool.h>

/* Exported Constants & Calculations -----------------------------------------*/

/**
 * @brief Động cơ JGB37-520-CE 12V 333RPM Specs
 * - 11 xung/vòng trên rotor motor (PPR)
 * - Tỉ số hộp số giảm tốc: 30:1
 * - Chế độ giải mã Quadrature x4 (TIM_ENCODERMODE_TI12): đếm 4 cạnh trên mỗi chu kỳ xung
 * - Tổng số xung trên 1 vòng trục ra bánh xe: 11 * 30 * 4 = 1320 CPR (Counts Per Revolution)
 */
#define ENCODER_MOTOR_PPR               ((uint32_t)11U)
#define ENCODER_GEAR_RATIO              ((uint32_t)30U)
#define ENCODER_QUADRATURE_MULTIPLIER   ((uint32_t)4U)
#define ENCODER_TOTAL_CPR               (ENCODER_MOTOR_PPR * ENCODER_GEAR_RATIO * ENCODER_QUADRATURE_MULTIPLIER) /* 1320U */

#define ENCODER_2PI                     (6.283185307179586f)

/* Pin Mapping Definitions (Có thể map lại nếu phần cứng thay đổi) */
#ifndef ENCODER1_CH1_PIN
#define ENCODER1_CH1_PIN                GPIO_PIN_0
#define ENCODER1_CH1_PORT               GPIOA
#endif

#ifndef ENCODER1_CH2_PIN
#define ENCODER1_CH2_PIN                GPIO_PIN_1
#define ENCODER1_CH2_PORT               GPIOA
#endif

#ifndef ENCODER2_CH1_PIN
#define ENCODER2_CH1_PIN                GPIO_PIN_6
#define ENCODER2_CH1_PORT               GPIOA
#endif

#ifndef ENCODER2_CH2_PIN
#define ENCODER2_CH2_PIN                GPIO_PIN_7
#define ENCODER2_CH2_PORT               GPIOA
#endif

/* SimpleFOC Low Pass Filter (LPF) Constants --------------------------------*/
#define ENCODER_LPF_DEFAULT_ENABLE      (1U)          /*!< 1U: Bật SimpleFOC LPF mặc định, 0U: Tắt (Raw) */
#define ENCODER_LPF_DEFAULT_CUTOFF_HZ   (25.0f)       /*!< Tần số cắt tối ưu 25Hz theo Covaciu (2023) */
#define ENCODER_LPF_DEFAULT_TF          (0.006366f)   /*!< Tf = 1 / (2 * PI * 25.0f) ≈ 6.37ms */
#define ENCODER_LPF_DT_MIN_SEC          (0.0001f)     /*!< Giới hạn an toàn tối thiểu dt (0.1ms) */
#define ENCODER_LPF_DT_MAX_SEC          (0.0200f)     /*!< Giới hạn an toàn tối đa dt (20ms) */
#define ENCODER_LPF_DT_FALLBACK_SEC     (0.0050f)     /*!< Chu kỳ dự phòng dt khi task jitter (5ms) */

/* Exported Types ------------------------------------------------------------*/

/**
 * @brief Định danh kênh Encoder trong hệ thống xe cân bằng.
 */
typedef enum
{
    ENCODER_1 = 0U,                     /*!< Encoder Bánh Trái (Motor 1 - TIM2) */
    ENCODER_2 = 1U,                     /*!< Encoder Bánh Phải (Motor 2 - TIM3) */
    ENCODER_COUNT = 2U
} Encoder_ID_t;

#define ENCODER_LEFT   ENCODER_1
#define ENCODER_RIGHT  ENCODER_2

/**
 * @brief Cấu trúc dữ liệu bộ lọc thông thấp SimpleFOC LowPassFilter (1st-Order Continuous Discretized).
 *        Mô hình toán học:
 *        alpha = Tf / (Tf + dt)
 *        y[k]  = (alpha * y[k-1]) + ((1.0f - alpha) * x[k])
 */
typedef struct
{
    float Tf;           /*!< Hằng số thời gian bộ lọc (giây): Tf = 1 / (2 * PI * fc) */
    float y_prev;       /*!< Giá trị đầu ra chu kỳ trước y[k-1] */
    bool  is_enabled;   /*!< Cờ cho phép áp dụng bộ lọc */
} LowPassFilter_t;

typedef LowPassFilter_t Encoder_LPF_t;

/**
 * @brief Cấu trúc dữ liệu quản lý từng kênh Encoder.
 */
typedef struct
{
    TIM_HandleTypeDef  *htim;           /*!< Con trỏ tới Timer phần cứng HAL */
    uint16_t           last_raw_cnt;    /*!< Giá trị counter 16-bit ở chu kỳ trước */
    int32_t            total_ticks;     /*!< Tổng xung tích lũy từ khi khởi động */
    int16_t            delta_ticks;     /*!< Số xung biến thiên trong chu kỳ mẫu vừa qua */
    float              raw_rpm;         /*!< Tốc độ thô chưa qua lọc (vòng/phút) */
    float              rpm;             /*!< Vận tốc quay vòng/phút sau khi qua bộ lọc LPF */
    float              rad_per_sec;     /*!< Vận tốc góc rad/s sau khi qua bộ lọc LPF */
    bool               is_inverted;     /*!< Đảo chiều quy ước số xung nếu động cơ quay ngược */
    bool               is_initialized;  /*!< Cờ xác nhận đã khởi tạo */
    LowPassFilter_t    lpf;             /*!< Bộ lọc SimpleFOC LowPassFilter nội tại */
} Encoder_Handle_t;

/* Exported Functions Prototypes ---------------------------------------------*/

/**
 * @brief  Khởi tạo kênh Encoder với Timer phần cứng.
 * @param  id: Định danh encoder (ENCODER_1 hoặc ENCODER_2).
 * @param  htim: Con trỏ tới TIM_HandleTypeDef đã cấu hình Encoder Interface.
 * @param  is_inverted: Đặt true nếu muốn đảo chiều âm/dương của xung đếm.
 * @retval HAL_OK nếu thành công, HAL_ERROR nếu tham số không hợp lệ.
 */
HAL_StatusTypeDef Encoder_Init(Encoder_ID_t id, TIM_HandleTypeDef *htim, bool is_inverted);

/**
 * @brief  Cập nhật trạng thái đếm xung và tính toán vận tốc cho một kênh Encoder.
 *         BẮT BUỘC gọi định kỳ trong Timer ISR hoặc Control Task (ví dụ 10ms).
 * @param  id: Định danh encoder.
 * @param  dt_sec: Chu kỳ lấy mẫu tính bằng giây (ví dụ 0.010f cho 10ms).
 */
void Encoder_Update(Encoder_ID_t id, float dt_sec);

/**
 * @brief  Cập nhật toàn bộ các kênh Encoder trong hệ thống.
 * @param  dt_sec: Chu kỳ lấy mẫu tính bằng giây (ví dụ 0.010f cho 10ms).
 */
void Encoder_UpdateAll(float dt_sec);

/**
 * @brief  Lấy tổng số xung đếm tích lũy của Encoder.
 * @param  id: Định danh encoder.
 * @retval Tổng số xung tích lũy (có dấu).
 */
int32_t Encoder_GetTotalTicks(Encoder_ID_t id);

/**
 * @brief  Lấy số xung biến thiên trong chu kỳ lấy mẫu gần nhất.
 * @param  id: Định danh encoder.
 * @retval Số xung delta (có dấu).
 */
int16_t Encoder_GetDeltaTicks(Encoder_ID_t id);

/**
 * @brief  Lấy tốc độ quay trục ra bánh xe (vòng/phút - RPM) sau khi qua bộ lọc LPF.
 * @param  id: Định danh encoder.
 * @retval Vận tốc quay RPM đã lọc (có dấu).
 */
float Encoder_GetRPM(Encoder_ID_t id);

/**
 * @brief  Lấy tốc độ quay trục ra bánh xe thô chưa qua bộ lọc (vòng/phút - Raw RPM).
 * @param  id: Định danh encoder.
 * @retval Vận tốc quay RPM thô (có dấu).
 */
float Encoder_GetRawRPM(Encoder_ID_t id);

/**
 * @brief  Lấy tốc độ góc trục ra bánh xe (rad/s) sau khi qua bộ lọc LPF.
 * @param  id: Định danh encoder.
 * @retval Vận tốc góc rad/s (có dấu).
 */
float Encoder_GetRadPerSec(Encoder_ID_t id);

/**
 * @brief  Cài đặt trực tiếp hằng số thời gian Tf (giây) cho bộ lọc SimpleFOC LPF.
 * @param  id: Định danh encoder.
 * @param  Tf: Hằng số thời gian Tf (ví dụ 0.006366f tương ứng fc = 25Hz).
 */
void Encoder_LPF_SetTf(Encoder_ID_t id, float Tf);

/**
 * @brief  Cài đặt tần số cắt fc (Hz) cho bộ lọc SimpleFOC LPF (tự động tính Tf = 1 / (2*PI*fc)).
 * @param  id: Định danh encoder.
 * @param  cutoff_hz: Tần số cắt mong muốn (Hz, ví dụ 25.0f).
 */
void Encoder_LPF_SetCutoffHz(Encoder_ID_t id, float cutoff_hz);

/**
 * @brief  Bật hoặc tắt bộ lọc LPF cho kênh Encoder.
 * @param  id: Định danh encoder.
 * @param  enable: true để kích hoạt lọc, false để sử dụng vận tốc thô.
 */
void Encoder_LPF_SetEnabled(Encoder_ID_t id, bool enable);

/**
 * @brief  Bật hoặc tắt bộ lọc LPF cho toàn bộ các kênh Encoder trong hệ thống.
 * @param  enable: true để kích hoạt lọc, false để sử dụng vận tốc thô (Raw).
 */
void Encoder_LPF_SetEnabledAll(bool enable);

/**
 * @brief  Kiểm tra trạng thái bộ lọc LPF của kênh Encoder.
 * @param  id: Định danh encoder.
 * @retval true nếu đang bật, false nếu đang tắt.
 */
bool Encoder_LPF_IsEnabled(Encoder_ID_t id);

/**
 * @brief  Lấy con trỏ cấu trúc dữ liệu của kênh Encoder (Read-Only).
 * @param  id: Định danh encoder.
 * @retval Con trỏ tới Encoder_Handle_t const.
 */
const Encoder_Handle_t *Encoder_GetHandle(Encoder_ID_t id);

/**
 * @brief  Reset tổng số xung và trạng thái counter về 0.
 * @param  id: Định danh encoder.
 */
void Encoder_Reset(Encoder_ID_t id);

/**
 * @brief  Reset tất cả các kênh Encoder trong hệ thống.
 */
void Encoder_ResetAll(void);

#ifdef __cplusplus
}
#endif

#endif /* ENCODER_H */
