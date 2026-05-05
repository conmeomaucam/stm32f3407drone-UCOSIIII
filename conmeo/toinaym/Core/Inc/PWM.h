#ifndef _PWM_H_
#define _PWM_H_

#include "stm32f4xx_hal.h" // Sử dụng thư viện HAL thay cho SPL

// Hệ số chuyển đổi x (Capture) sang CCR (Compare)
// ARR = 2000, PSC = 21 -> Tần số ~2000Hz
#define PWM_IN_OUT_VAL  0.31		

/* Prototype các hàm */
void PWM_Init(void);
void Motor_Start(void);
void PWM_OUT(void);

#endif