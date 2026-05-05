#include "PWM.h"
#include "stm32f4xx_hal.h"
#include "includes.h"

// Biến toàn cục chứa giá trị 7 kênh PWM (1000-2000us) từ RC_PWM.c
// GEMINI.md: Sẽ được định nghĩa trong RC_PWM.c
extern volatile uint16_t rc_pwm_values[7];

extern TIM_HandleTypeDef htim3; // chua handle typeDef cua tim3, ve cau hinh lai tren cubemx
/**
 * @brief Khởi động 4 kênh PWM của Timer 3
 */



 void PWM_Init(void) {
    // Cấu hình Timer 3 để tạo tín hiệu PWM


    
    // sua lai tuy cau hinh esc
    
    
    // bat xuat xung cho ca 4 kenh dau ra
    //(PA6, PA7, PB0, PB1)

    // BƯỚC 1 HIỆU CHUẨN ESC (CALIBRATION): 
    // SAU KHI CALIB XONG: Ép cứng tín hiệu 1000us (Mức ga THẤP NHẤT) khi khởi động.
    // Đây là trạng thái an toàn, báo cho ESC biết điểm ga thấp nhất.
    __HAL_TIM_SET_COMPARE(&htim3, TIM_CHANNEL_1, 1000);
    __HAL_TIM_SET_COMPARE(&htim3, TIM_CHANNEL_2, 1000);
    __HAL_TIM_SET_COMPARE(&htim3, TIM_CHANNEL_3, 1000);
    __HAL_TIM_SET_COMPARE(&htim3, TIM_CHANNEL_4, 1000);

    // Bật xuất xung trên cả 4 kênh đầu ra (PA6, PA7, PB0, PB1)
    HAL_TIM_PWM_Start(&htim3, TIM_CHANNEL_1);
    HAL_TIM_PWM_Start(&htim3, TIM_CHANNEL_2);
    HAL_TIM_PWM_Start(&htim3, TIM_CHANNEL_3);
    HAL_TIM_PWM_Start(&htim3, TIM_CHANNEL_4);
    
    // Không đặt giá trị PWM ban đầu ở đây.
    // Quy trình arming/calibration trong Motor_Start() sẽ chịu trách nhiệm
    // gửi tín hiệu đầu tiên (MAX throttle) đến ESC.
}

/**
 * @brief Quy trình đánh thức ESC (Arming Sequence)
 */
void Motor_Start(void)
{
    OS_ERR err;
    
    // SAU KHI CALIB XONG: Chỉ cần chờ một khoảng ngắn (2 giây) để ESC khởi động
    // và nhận tín hiệu 1000us (đã được xuất từ PWM_Init).
    // ESC sẽ phát ra tiếng bíp báo hiệu đã sẵn sàng.
    OSTimeDlyHMSM(0, 0, 2, 0, OS_OPT_TIME_HMSM_STRICT, &err); 
}


/**
 * @brief Giới hạn giá trị trong dải an toàn
 */
static float limit(float x, float minv, float maxv) {
	return x < minv ? minv : (x > maxv ? maxv : x);
}

/**
 * @brief Xuất xung PWM dựa trên kênh ga (Test trực tiếp)
 */
void PWM_OUT(void)
{
	uint32_t PWMInCh3;
    
    // Lấy giá trị kênh 3 (Throttle) từ mảng rc_pwm_values
    // Giá trị này đã ở dạng micro-giây (us), nên không cần map lại
	PWMInCh3 = (uint32_t)limit((float)rc_pwm_values[2], 1000.0f, 2000.0f);
	
    // Nạp giá trị vào thanh ghi so sánh (CCR)
	__HAL_TIM_SET_COMPARE(&htim3, TIM_CHANNEL_1, PWMInCh3);
	__HAL_TIM_SET_COMPARE(&htim3, TIM_CHANNEL_2, PWMInCh3);
	__HAL_TIM_SET_COMPARE(&htim3, TIM_CHANNEL_3, PWMInCh3);
	__HAL_TIM_SET_COMPARE(&htim3, TIM_CHANNEL_4, PWMInCh3);
}
