/**
 * @file    RC_PWM.h
 * @brief   Driver để đọc tín hiệu PWM từ RC Receiver bằng phương pháp Timer Input Capture.
 * @author  Gemini
 * @date    29/03/2026
 */

#ifndef RC_PWM_H
#define RC_PWM_H

#include <stdint.h>

/* ─────────────────────────────────────────────────────────────── */
/*                          DEFINES & MACROS                         */
/* ─────────────────────────────────────────────────────────────── */

/**
 * @brief Tổng số kênh RC PWM cần đọc.
 * Thay đổi giá trị này nếu số kênh thay đổi.
 */
#define RC_PWM_CHANNEL_COUNT 7

/**
 * @brief Chỉ số (index) của các kênh trong mảng rc_pwm_values.
 * Giúp mã nguồn dễ đọc hơn thay vì dùng các con số "magic".
 * Ví dụ: rc_pwm_values[RC_CHAN_THROTTLE]
 */
enum RC_Channel_Index {
    RC_CHAN_THROTTLE = 0,
    RC_CHAN_ROLL     = 1,
    RC_CHAN_PITCH    = 2,
    RC_CHAN_YAW      = 3,
    RC_CHAN_ARM      = 4,
    RC_CHAN_MODE     = 5,
    RC_CHAN_AUX      = 6
};

/* ─────────────────────────────────────────────────────────────── */
/*                         GLOBAL VARIABLES                          */
/* ─────────────────────────────────────────────────────────────── */

/**
 * @brief Mảng toàn cục, `volatile`, chứa giá trị độ rộng xung (µs) của 7 kênh RC.
 * 
 * Đây là "đầu ra" của module này. Các module khác (ví dụ: PID, motor mixing)
 * sẽ `extern` và đọc trực tiếp từ mảng này.
 * `volatile` là bắt buộc vì mảng được cập nhật trong ngắt (ISR) và được
 * đọc ở luồng chương trình chính.
 */
extern volatile uint16_t rc_pwm_values[RC_PWM_CHANNEL_COUNT];


/* ─────────────────────────────────────────────────────────────── */
/*                     FUNCTION PROTOTYPES                         */
/* ─────────────────────────────────────────────────────────────── */

/**
 * @brief Khởi tạo GPIO và Timer (TIM1, TIM2) cho 7 kênh Input Capture.
 * 
 * Phải được gọi một lần trong task khởi động hệ thống, sau khi
 * `SystemClock_Config()` và trước khi scheduler của RTOS bắt đầu nếu có thể,
 * hoặc trong task startup.
 */
void RC_PWM_Init(void);

/**
 * @brief Lấy giá trị của một kênh RC cụ thể.
 * 
 * @param channel_index Chỉ số của kênh (0-6), nên dùng enum RC_Channel_Index.
 * @return uint16_t Giá trị độ rộng xung của kênh đó (µs).
 */
uint16_t RC_PWM_GetValue(uint8_t channel_index);

/**
 * @brief Kiểm tra trạng thái "Arm" của quadcopter.
 * 
 * Đọc giá trị của kênh ARM và so sánh với một ngưỡng.
 * @return 1 nếu đã arm, 0 nếu chưa.
 */
uint8_t RC_PWM_IsArmed(void);


#endif // RC_PWM_H
