/**
 * @file    RC_PWM.c
 * @brief   Driver để đọc tín hiệu PWM từ RC Receiver bằng phương pháp Timer Input Capture.
 * @author  Gemini
 * @date    29/03/2026
 *
 * @note
 *  - (FIXED v2) Sửa lỗi "undeclared type 'TIM_Channel'". Kiểu dữ liệu đúng là uint32_t.
 *  - (FIXED v1) Sửa lỗi "implicit declaration" do dùng hàm HAL_TIM_GetChannelPolarity không tồn tại.
 *    Thay thế bằng mảng `ic_channel_state` để quản lý trạng thái.
 *  - Yêu cầu CubeMX đã cấu hình TIM1, TIM2 và các chân GPIO tương ứng.
 */

#include "RC_PWM.h"
#include "stm32f4xx_hal.h"

/* ─────────────────────────────────────────────────────────────── */
/*                          DEFINES & TYPEDEFS                       */
/* ─────────────────────────────────────────────────────────────── */

#define RC_ARM_THRESHOLD 1700U
#define RC_PWM_VALID_MIN 800U
#define RC_PWM_VALID_MAX 2200U

typedef enum {
    RC_STATE_WAITING_RISING_EDGE = 0,
    RC_STATE_WAITING_FALLING_EDGE = 1
} rc_ic_state_e;

/* ─────────────────────────────────────────────────────────────── */
/*              EXTERNAL & FORWARD DECLARATIONS                    */
/* ─────────────────────────────────────────────────────────────── */

extern TIM_HandleTypeDef htim1;
extern TIM_HandleTypeDef htim2;

/* ─────────────────────────────────────────────────────────────── */
/*                         GLOBAL VARIABLES                          */
/* ─────────────────────────────────────────────────────────────── */

volatile uint16_t rc_pwm_values[RC_PWM_CHANNEL_COUNT] = {
    1000, 1500, 1500, 1500, 1000, 1000, 1000
};

static volatile uint32_t ic_capture_values[RC_PWM_CHANNEL_COUNT] = {0};
static volatile rc_ic_state_e ic_channel_state[RC_PWM_CHANNEL_COUNT] = {RC_STATE_WAITING_RISING_EDGE};

/* ─────────────────────────────────────────────────────────────── */
/*                     IMPLEMENTATION: INIT                        */
/* ─────────────────────────────────────────────────────────────── */

void RC_PWM_Init(void) {
    for (int i = 0; i < RC_PWM_CHANNEL_COUNT; i++) {
        ic_channel_state[i] = RC_STATE_WAITING_RISING_EDGE;
    }

    HAL_TIM_IC_Start_IT(&htim2, TIM_CHANNEL_1); // PA0 - CH1 Throttle
    HAL_TIM_IC_Start_IT(&htim2, TIM_CHANNEL_2); // PA1 - CH2 Roll
    HAL_TIM_IC_Start_IT(&htim2, TIM_CHANNEL_3); // PB10- CH7 Aux

    HAL_TIM_IC_Start_IT(&htim1, TIM_CHANNEL_1); // PA8 - CH3 Pitch
    HAL_TIM_IC_Start_IT(&htim1, TIM_CHANNEL_2); // PA9 - CH4 Yaw
    HAL_TIM_IC_Start_IT(&htim1, TIM_CHANNEL_3); // BẬT LẠI PA10 (CH5) ĐỂ TUNING
    HAL_TIM_IC_Start_IT(&htim1, TIM_CHANNEL_4); // PA11- CH6 Mode
}

/* ─────────────────────────────────────────────────────────────── */
/*                IMPLEMENTATION: CALLBACK HANDLER                 */
/* ─────────────────────────────────────────────────────────────── */

void HAL_TIM_IC_CaptureCallback(TIM_HandleTypeDef *htim)
{
    uint32_t active_channel_const = htim->Channel;
    uint32_t channel_for_hal_api; // <<-- SỬA LỖI: Dùng kiểu uint32_t
    uint32_t captured_value;
    uint8_t  rc_channel_index;

    // 1. Xác định kênh RC và kênh HAL API tương ứng
    if (htim->Instance == TIM1) {
        switch (active_channel_const) {
            case HAL_TIM_ACTIVE_CHANNEL_1: rc_channel_index = RC_CHAN_PITCH; channel_for_hal_api = TIM_CHANNEL_1; break;
            case HAL_TIM_ACTIVE_CHANNEL_2: rc_channel_index = RC_CHAN_YAW;   channel_for_hal_api = TIM_CHANNEL_2; break;
            case HAL_TIM_ACTIVE_CHANNEL_3: rc_channel_index = RC_CHAN_ARM;   channel_for_hal_api = TIM_CHANNEL_3; break;
            case HAL_TIM_ACTIVE_CHANNEL_4: rc_channel_index = RC_CHAN_MODE;  channel_for_hal_api = TIM_CHANNEL_4; break;
            default: return;
        }
    } else if (htim->Instance == TIM2) {
        switch (active_channel_const) {
            case HAL_TIM_ACTIVE_CHANNEL_1: rc_channel_index = RC_CHAN_THROTTLE; channel_for_hal_api = TIM_CHANNEL_1; break;
            case HAL_TIM_ACTIVE_CHANNEL_2: rc_channel_index = RC_CHAN_ROLL;     channel_for_hal_api = TIM_CHANNEL_2; break;
            case HAL_TIM_ACTIVE_CHANNEL_3: rc_channel_index = RC_CHAN_AUX;      channel_for_hal_api = TIM_CHANNEL_3; break;
            default: return;
        }
    } else {
        return;
    }

    // 2. Xử lý dựa trên trạng thái (state) của kênh
    if (ic_channel_state[rc_channel_index] == RC_STATE_WAITING_RISING_EDGE)
    {
        ic_capture_values[rc_channel_index] = HAL_TIM_ReadCapturedValue(htim, channel_for_hal_api);
        ic_channel_state[rc_channel_index] = RC_STATE_WAITING_FALLING_EDGE;
        __HAL_TIM_SET_CAPTUREPOLARITY(htim, channel_for_hal_api, TIM_INPUTCHANNELPOLARITY_FALLING);
    }
    else // Đang chờ cạnh XUỐNG
    {
        captured_value = HAL_TIM_ReadCapturedValue(htim, channel_for_hal_api);
        uint32_t pulse_width;

        if (captured_value >= ic_capture_values[rc_channel_index]) {
            pulse_width = captured_value - ic_capture_values[rc_channel_index];
        } else {
            pulse_width = (htim->Instance->ARR - ic_capture_values[rc_channel_index]) + captured_value + 1;
        }

        if (pulse_width >= RC_PWM_VALID_MIN && pulse_width <= RC_PWM_VALID_MAX) {
            rc_pwm_values[rc_channel_index] = (uint16_t)pulse_width;
        }

        ic_channel_state[rc_channel_index] = RC_STATE_WAITING_RISING_EDGE;
        __HAL_TIM_SET_CAPTUREPOLARITY(htim, channel_for_hal_api, TIM_INPUTCHANNELPOLARITY_RISING);
    }
}

/* ─────────────────────────────────────────────────────────────── */
/*                   IMPLEMENTATION: HELPER APIS                     */
/* ─────────────────────────────────────────────────────────────── */

uint16_t RC_PWM_GetValue(uint8_t channel_index) {
    if (channel_index < RC_PWM_CHANNEL_COUNT) {
        return rc_pwm_values[channel_index];
    }
    return 0;
}

uint8_t RC_PWM_IsArmed(void) {
    // Chuyển sang đọc trạng thái kênh 6 (Mode) thay vì kênh 5
    return (rc_pwm_values[RC_CHAN_MODE] >= RC_ARM_THRESHOLD) ? 1U : 0U;
}
