/**
  ******************************************************************************
  * @file           : encoder.c
  * @brief          : Driver implementation for Quadrature Encoders.
  *                   Target Motor: JGB37-520 (12V 333RPM, Gearbox 30:1, 11 PPR).
  *                   Target MCU  : STM32F103C8T6 (TIM2, TIM3 in Encoder Mode TI12).
  *                   Standards   : MISRA C:2012, Barr Group Embedded C.
  ******************************************************************************
  */

/* Includes ------------------------------------------------------------------*/
#include "encoder.h"
#include <stddef.h>
#include <math.h>

/* Private Variables ---------------------------------------------------------*/

/**
 * @brief Mảng đối tượng Encoder được cấp phát tĩnh lúc biên dịch (Zero-Allocation policy).
 */
static Encoder_Handle_t s_encoders[ENCODER_COUNT];

/* Public Functions Implementation -------------------------------------------*/

/**
 * @brief  Khởi tạo kênh Encoder với Timer phần cứng.
 * @param  id: Định danh encoder (ENCODER_1 hoặc ENCODER_2).
 * @param  htim: Con trỏ tới TIM_HandleTypeDef đã cấu hình Encoder Interface.
 * @param  is_inverted: true để đảo chiều âm/dương của xung đếm.
 * @retval HAL_OK nếu thành công, HAL_ERROR nếu tham số không hợp lệ.
 */
HAL_StatusTypeDef Encoder_Init(Encoder_ID_t id, TIM_HandleTypeDef *htim, bool is_inverted)
{
    if ((id >= ENCODER_COUNT) || (htim == NULL))
    {
        return HAL_ERROR;
    }

    s_encoders[id].htim           = htim;
    s_encoders[id].last_raw_cnt   = 0U;
    s_encoders[id].total_ticks    = 0;
    s_encoders[id].delta_ticks    = 0;
    s_encoders[id].raw_rpm        = 0.0f;
    s_encoders[id].rpm            = 0.0f;
    s_encoders[id].rad_per_sec    = 0.0f;
    s_encoders[id].is_inverted    = is_inverted;
    s_encoders[id].is_initialized = false;

    /* Khởi tạo cấu trúc SimpleFOC LowPassFilter với fc = 25Hz (Tf ≈ 6.37ms) theo Covaciu (2023) */
    s_encoders[id].lpf.Tf         = ENCODER_LPF_DEFAULT_TF;
    s_encoders[id].lpf.y_prev     = 0.0f;
    s_encoders[id].lpf.is_enabled = (ENCODER_LPF_DEFAULT_ENABLE != 0U);

    /* Đặt giá trị thanh ghi đếm CNT của phần cứng Timer về 0 */
    __HAL_TIM_SET_COUNTER(htim, 0U);

    /* Khởi động ngoại vi Timer ở chế độ Encoder Interface trên cả 2 kênh */
    if (HAL_TIM_Encoder_Start(htim, TIM_CHANNEL_ALL) != HAL_OK)
    {
        return HAL_ERROR;
    }

    s_encoders[id].is_initialized = true;

    return HAL_OK;
}

/**
 * @brief  Cập nhật trạng thái đếm xung và tính toán vận tốc cho một kênh Encoder.
 *         Sử dụng phép bù hai 16-bit để tự động xử lý hiện tượng tràn counter (wrap-around)
 *         và áp dụng bộ lọc số thông thấp IIR bậc 1 để triệt tiêu nhiễu lượng tử hóa xung.
 * @param  id: Định danh encoder.
 * @param  dt_sec: Chu kỳ lấy mẫu tính bằng giây (> 0.0f).
 */
void Encoder_Update(Encoder_ID_t id, float dt_sec)
{
    if ((id >= ENCODER_COUNT) || (!s_encoders[id].is_initialized) || (s_encoders[id].htim == NULL))
    {
        return;
    }

    /* Đọc giá trị tức thời thanh ghi CNT 16-bit của Timer */
    uint16_t current_cnt = (uint16_t)__HAL_TIM_GET_COUNTER(s_encoders[id].htim);

    /*
     * Tính toán số xung biến thiên (delta) trong chu kỳ dt:
     * Phép trừ số học 16-bit unsigned sau đó ép kiểu sang int16_t (Two's complement)
     * tự động xử lý chính xác cả 2 trường hợp:
     * 1. Đếm tiến tràn qua 65535 về 0 (Ví dụ: 2 - 65534 = 4 xung)
     * 2. Đếm lùi tràn dưới 0 về 65535 (Ví dụ: 65534 - 2 = -4 xung)
     */
    int16_t delta = (int16_t)(current_cnt - s_encoders[id].last_raw_cnt);

    /* Đảo dấu nếu cấu hình đảo chiều quay cho bánh xe */
    if (s_encoders[id].is_inverted)
    {
        delta = (int16_t)(-delta);
    }

    /* Lưu vết counter cho chu kỳ tiếp theo */
    s_encoders[id].last_raw_cnt = current_cnt;
    s_encoders[id].delta_ticks  = delta;

    /* Tích lũy tổng quãng đường di chuyển */
    s_encoders[id].total_ticks += (int32_t)delta;

    /* Tính toán vận tốc (RPM & rad/s) với điều kiện dt_sec hợp lệ */
    if (dt_sec > 0.000001f)
    {
        /*
         * Công thức tính vận tốc thô:
         * raw_rpm = (delta_ticks / CPR) * (60.0 / dt_sec)
         */
        float const cpr_f = (float)ENCODER_TOTAL_CPR;
        float const raw_rpm = (((float)delta * 60.0f) / (cpr_f * dt_sec));
        s_encoders[id].raw_rpm = raw_rpm;

        /* Áp dụng thuật toán SimpleFOC LowPassFilter (1st-Order continuous filter discretized) */
        if (s_encoders[id].lpf.is_enabled && (s_encoders[id].lpf.Tf > 0.0f))
        {
            /* Kẹp an toàn biến dt_sec phòng thủ task jitter / trễ scheduler bất thường */
            float dt_clamped = dt_sec;
            if ((dt_clamped < ENCODER_LPF_DT_MIN_SEC) || (dt_clamped > ENCODER_LPF_DT_MAX_SEC))
            {
                dt_clamped = ENCODER_LPF_DT_FALLBACK_SEC;
            }

            LowPassFilter_t *filter = &s_encoders[id].lpf;
            float const alpha = filter->Tf / (filter->Tf + dt_clamped);
            float const filtered_rpm = (alpha * filter->y_prev) + ((1.0f - alpha) * raw_rpm);

            filter->y_prev = filtered_rpm;
            s_encoders[id].rpm = filtered_rpm;
        }
        else
        {
            s_encoders[id].rpm = raw_rpm;
        }

        /* rad/s = RPM * (2 * PI / 60) */
        s_encoders[id].rad_per_sec = s_encoders[id].rpm * (ENCODER_2PI / 60.0f);
    }
}

/**
 * @brief  Cập nhật toàn bộ các kênh Encoder trong hệ thống.
 * @param  dt_sec: Chu kỳ lấy mẫu tính bằng giây.
 */
void Encoder_UpdateAll(float dt_sec)
{
    uint32_t i;
    for (i = 0U; i < (uint32_t)ENCODER_COUNT; ++i)
    {
        Encoder_Update((Encoder_ID_t)i, dt_sec);
    }
}

/**
 * @brief  Lấy tổng số xung đếm tích lũy của Encoder.
 * @param  id: Định danh encoder.
 * @retval Tổng số xung tích lũy (có dấu).
 */
int32_t Encoder_GetTotalTicks(Encoder_ID_t id)
{
    if (id >= ENCODER_COUNT)
    {
        return 0;
    }
    return s_encoders[id].total_ticks;
}

/**
 * @brief  Lấy số xung biến thiên trong chu kỳ lấy mẫu gần nhất.
 * @param  id: Định danh encoder.
 * @retval Số xung delta (có dấu).
 */
int16_t Encoder_GetDeltaTicks(Encoder_ID_t id)
{
    if (id >= ENCODER_COUNT)
    {
        return 0;
    }
    return s_encoders[id].delta_ticks;
}

/**
 * @brief  Lấy tốc độ quay trục ra bánh xe (vòng/phút - RPM).
 * @param  id: Định danh encoder.
 * @retval Vận tốc quay RPM (có dấu).
 */
float Encoder_GetRPM(Encoder_ID_t id)
{
    if (id >= ENCODER_COUNT)
    {
        return 0.0f;
    }
    return s_encoders[id].rpm;
}

/**
 * @brief  Lấy tốc độ góc trục ra bánh xe (rad/s).
 * @param  id: Định danh encoder.
 * @retval Vận tốc góc rad/s (có dấu).
 */
float Encoder_GetRadPerSec(Encoder_ID_t id)
{
    if (id >= ENCODER_COUNT)
    {
        return 0.0f;
    }
    return s_encoders[id].rad_per_sec;
}

/**
 * @brief  Lấy con trỏ cấu trúc dữ liệu của kênh Encoder (Read-Only).
 * @param  id: Định danh encoder.
 * @retval Con trỏ tới Encoder_Handle_t const.
 */
const Encoder_Handle_t *Encoder_GetHandle(Encoder_ID_t id)
{
    if (id >= ENCODER_COUNT)
    {
        return NULL;
    }
    return &s_encoders[id];
}

/**
 * @brief  Reset tổng số xung và trạng thái counter về 0.
 * @param  id: Định danh encoder.
 */
void Encoder_Reset(Encoder_ID_t id)
{
    if ((id >= ENCODER_COUNT) || (!s_encoders[id].is_initialized))
    {
        return;
    }

    if (s_encoders[id].htim != NULL)
    {
        __HAL_TIM_SET_COUNTER(s_encoders[id].htim, 0U);
    }
    s_encoders[id].last_raw_cnt = 0U;
    s_encoders[id].total_ticks  = 0;
    s_encoders[id].delta_ticks  = 0;
    s_encoders[id].raw_rpm      = 0.0f;
    s_encoders[id].rpm          = 0.0f;
    s_encoders[id].rad_per_sec  = 0.0f;
    s_encoders[id].lpf.y_prev   = 0.0f;
}

/**
 * @brief  Reset tất cả các kênh Encoder trong hệ thống.
 */
void Encoder_ResetAll(void)
{
    uint32_t i;
    for (i = 0U; i < (uint32_t)ENCODER_COUNT; ++i)
    {
        Encoder_Reset((Encoder_ID_t)i);
    }
}

/**
 * @brief  Lấy tốc độ quay trục ra bánh xe thô chưa qua bộ lọc (RPM).
 * @param  id: Định danh encoder.
 * @retval Vận tốc quay RPM thô (có dấu).
 */
float Encoder_GetRawRPM(Encoder_ID_t id)
{
    if (id >= ENCODER_COUNT)
    {
        return 0.0f;
    }
    return s_encoders[id].raw_rpm;
}

/**
 * @brief  Cài đặt trực tiếp hằng số thời gian Tf (giây) cho bộ lọc SimpleFOC LPF.
 * @param  id: Định danh encoder.
 * @param  Tf: Hằng số thời gian Tf (ví dụ 0.006366f tương ứng fc = 25Hz).
 */
void Encoder_LPF_SetTf(Encoder_ID_t id, float Tf)
{
    if ((id >= ENCODER_COUNT) || (Tf < 0.0f))
    {
        return;
    }
    s_encoders[id].lpf.Tf = Tf;
}

/**
 * @brief  Cài đặt tần số cắt fc (Hz) cho bộ lọc SimpleFOC LPF (tự động tính Tf = 1 / (2*PI*fc)).
 * @param  id: Định danh encoder.
 * @param  cutoff_hz: Tần số cắt mong muốn (Hz, ví dụ 25.0f).
 */
void Encoder_LPF_SetCutoffHz(Encoder_ID_t id, float cutoff_hz)
{
    if ((id >= ENCODER_COUNT) || (cutoff_hz <= 0.0f))
    {
        return;
    }
    /* Tf = 1 / (2 * PI * fc) */
    s_encoders[id].lpf.Tf = 1.0f / (ENCODER_2PI * cutoff_hz);
}

/**
 * @brief  Bật hoặc tắt bộ lọc LPF cho kênh Encoder.
 * @param  id: Định danh encoder.
 * @param  enable: true để kích hoạt lọc, false để sử dụng vận tốc thô.
 */
void Encoder_LPF_SetEnabled(Encoder_ID_t id, bool enable)
{
    if (id >= ENCODER_COUNT)
    {
        return;
    }

    s_encoders[id].lpf.is_enabled = enable;
    if (!enable)
    {
        s_encoders[id].lpf.y_prev = 0.0f;
    }
}

/**
 * @brief  Bật hoặc tắt bộ lọc LPF cho toàn bộ các kênh Encoder trong hệ thống.
 * @param  enable: true để kích hoạt lọc, false để sử dụng vận tốc thô (Raw).
 */
void Encoder_LPF_SetEnabledAll(bool enable)
{
    uint32_t i;
    for (i = 0U; i < (uint32_t)ENCODER_COUNT; ++i)
    {
        s_encoders[i].lpf.is_enabled = enable;
        if (!enable)
        {
            s_encoders[i].lpf.y_prev = 0.0f;
        }
    }
}

/**
 * @brief  Kiểm tra trạng thái bộ lọc LPF của kênh Encoder.
 * @param  id: Định danh encoder.
 * @retval true nếu đang bật, false nếu đang tắt.
 */
bool Encoder_LPF_IsEnabled(Encoder_ID_t id)
{
    if (id >= ENCODER_COUNT)
    {
        return false;
    }
    return s_encoders[id].lpf.is_enabled;
}
