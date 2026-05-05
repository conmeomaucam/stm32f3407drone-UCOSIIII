#ifndef _SERIAL_H_
#define _SERIAL_H_

#include "stdio.h"
#include <stdint.h>


#include "stm32f4xx_hal.h" // thêm thư viện HAL của STM32F4xx để sử dụng các hàm và định nghĩa liên quan đến phần cứng STM32F4xx


extern UART_HandleTypeDef huart1 ; // khai báo biến huart1 để sử dụng trong các hàm gửi dữ liệu qua UART1


#define BYTE0(dwTemp) (*((char *)(&dwTemp)))
#define BYTE1(dwTemp) (*((char *)(&dwTemp) + 1))
#define BYTE2(dwTemp) (*((char *)(&dwTemp) + 2))
#define BYTE3(dwTemp) (*((char *)(&dwTemp) + 3))
	


void Serial_SendByte(uint16_t Byte);
void UART1_Send_Array(unsigned char send_array[], unsigned char num);
void Serial_SendArray(uint8_t *Array, uint16_t Length);
void Serial_SendString(char *String);
uint32_t Serial_Power(uint32_t X, uint32_t Y);
void Serial_SendNumber(uint32_t Number, uint8_t Length);
void Serial_Printf(char *format, ...);
uint8_t Serial_GetRxFlag(void);
uint16_t Serial_GetRxData(void);


void Printf_Qua(float q0, float q1, float q2, float q3);

void Send_QuaBUFF(void);
void Send_EulerBUFF(void);
void Send_MotorBUFF(void);
void Send_IMUBUFF(void);

/**
 * @brief Truyền tốc độ thực tế của 4 động cơ lên phần mềm ANO theo giao thức V4.01.
 * @param m1, m2, m3, m4: Tốc độ động cơ (0 - 1000).
 * @note Để hiển thị đúng trên ANO, thứ tự nên là: (Front-Left, Front-Right, Rear-Left, Rear-Right).
 *       Dựa trên PID.c, lời gọi sẽ là: ANO_Send_Motor_Speed(motor4, motor1, motor3, motor2);
 */
void ANO_Send_Motor_Speed(uint16_t m1, uint16_t m2, uint16_t m3, uint16_t m4);

#endif
