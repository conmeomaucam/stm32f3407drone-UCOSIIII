//#include "Delay.h"
#include <stdio.h>
#include <stdarg.h>
#include "Serial.h"
#include "main.h"
#include <stdint.h>
#include <stm32f4xx_hal.h>
#include <stdlib.h>
#include <MPU6050.h>
#include "MPU6050_Reg.h"
#include "PID.h"
// Dự án này chạy trên RTOS, không cần công tắc

#define DEBUG_BROOMSTICK 0
#define SYSTEM_SUPPORT_OS


#include "includes.h"

uint16_t Serial_RxData;		
uint8_t Serial_RxFlag;		
extern Angle angle;
extern float Temperature;
extern float acc[3], gyro[3], mag[3];
extern int16_t Acel[3], Gyro[3], Mag[3]; // Thêm extern để lấy dữ liệu thô
extern volatile float q0, q1, q2, q3; // Thêm volatile để khớp với MahonyAHRS
extern float LPF_ALPHA; // Lấy biến LPF_ALPHA từ app_main.c để gửi lên ANO
extern TIM_HandleTypeDef htim3;
extern UART_HandleTypeDef huart2; // khai báo biến huart1 để sử dụng trong các hàm gửi dữ liệu qua UART1
extern PID_t rollInner;
extern PID_t rollOuter;
extern PID_t pitchInner;
extern PID_t pitchOuter;


// --- BIẾN TOÀN CỤC CHO PID TUNING QUA MATLAB ---
char rx_buffer[50];
uint8_t rx_index = 0;
uint8_t rx_data_ready = 0;

extern OS_Q Router_Q;
char msg_pool[30][50]; // Tăng pool lên 30 để hứng trọn lệnh từ Web Dashboard
uint8_t pool_idx = 0;
// ------------------------------------------------

// hàm này dùng để gửi một byte dữ liệu qua UART1, sử dụng hàm HAL_UART_Transmit của thư viện HAL để truyền dữ liệu. Tham số Byte là dữ liệu cần gửi, được truyền dưới dạng uint16_t nhưng chỉ gửi 1 byte (8 bit) nên chỉ sử dụng phần thấp của Byte.
void Serial_SendByte(uint16_t Byte)
{
	HAL_UART_Transmit(&huart2, (uint8_t *)&Byte, 1, HAL_MAX_DELAY);

}

// hàm này dùng để gửi một mảng dữ liệu qua UART2
void UART2_Send_Array(unsigned char send_array[], unsigned char num){
	HAL_UART_Transmit(&huart2, send_array, num, HAL_MAX_DELAY);
}

// hàm này dùng để gửi một mảng dữ liệu qua UART2, tham số Array là con trỏ đến mảng dữ liệu cần gửi, Length là độ dài của mảng. Hàm sẽ lặp qua từng phần tử của mảng và gọi hàm Serial_SendByte để gửi từng byte một.
void Serial_SendArray(uint8_t *Array, uint16_t Length)
{
	uint16_t i;
	for(i=0; i<Length; i++)
	{
		Serial_SendByte(Array[i]);
	}
}

// hàm này dùng để gửi một chuỗi ký tự (string) qua UART2, tham số String là con trỏ đến chuỗi cần gửi. Hàm sẽ lặp qua từng ký tự của chuỗi cho đến khi gặp ký tự kết thúc chuỗi '\0' và gọi hàm Serial_SendByte để gửi từng ký tự một.
void Serial_SendString(char *String)
{
	uint8_t i;
	for(i=0; String[i] != '\0'; i++)
	{
		Serial_SendByte(String[i]);
	}
}
// hàm này dùng để tính lũy thừa của một số, tham số X là cơ số, Y là số mũ. Hàm sẽ lặp Y lần và nhân kết quả với X mỗi lần để tính lũy thừa. Kết quả cuối cùng sẽ được trả về.
uint32_t Serial_Power(uint32_t X, uint32_t Y)
{
	uint32_t result = 1;
	while(Y--)
	{
		result *= X;
	}
	return result;
}

void Serial_SendNumber(uint32_t Number, uint8_t Length)
{
	uint8_t i;
	for(i=0; i<Length; i++)
	{
		Serial_SendByte(Number / Serial_Power(10,Length - i - 1 ) % 10 + '0');
	}
}

// hàm này dùng để gửi một số nguyên qua UART1, tham số Number là số cần gửi, Length là độ dài của số (số chữ số). Hàm sẽ lặp qua từng chữ số của số từ trái sang phải và gọi hàm Serial_SendByte để gửi từng chữ số một dưới dạng ký tự (bằng cách cộng với '0' để chuyển đổi từ số sang ký tự).
void Serial_Printf(char *format, ...)
{
	char String[100];
	va_list arg;
	va_start(arg, format);
	vsprintf(String, format, arg);
	va_end(arg);
	Serial_SendString(String);
}

uint16_t Serial_GetRxData(void)
{
	return Serial_RxData;
}

uint8_t Serial_GetRxFlag(void)
{

	if(Serial_RxFlag == 1)
	{
		Serial_RxFlag = 0;
		return 1;
	}
	return 0;
}	




void USART2_IRQHandler(void)
{
	// NẾU BẬT CÔNG TẮC CÓ HỆ ĐIỀU HÀNH
	OSIntEnter();
	// --- PHẦN LÕI HAL LUÔN CHẠY DÙ CÓ OS HAY KHÔNG ---
	if(__HAL_UART_GET_FLAG(&huart2, UART_FLAG_RXNE) != RESET)
	{
        // Đọc 1 ký tự
		char c = (char)(huart2.Instance->DR & (uint16_t)0x01FF);
        
        // Nếu là ký tự kết thúc \n hoặc \r, chốt chuỗi
        if(c == '\n' || c == '\r') {
            if(rx_index > 0) {
                rx_buffer[rx_index] = '\0'; // Kết thúc chuỗi
                
                // Copy vào pool và đẩy vào OS Queue (An toàn trong ISR)
                strcpy(msg_pool[pool_idx], rx_buffer);
                OS_ERR err;
                OSQPost(&Router_Q, (void *)msg_pool[pool_idx], rx_index + 1, OS_OPT_POST_FIFO, &err);
                
                pool_idx = (pool_idx + 1) % 30; // Chạy vòng tròn với 30 phần tử
                rx_data_ready = 1; 
                rx_index = 0;      
            }
        } 
        else {
            // Nạp vào buffer nếu chưa đầy
            if(rx_index < 49) {
                rx_buffer[rx_index++] = c;
            }
        }
	}
    
    // Xóa cờ lỗi để chống treo khi cắm/rút cáp
    if(__HAL_UART_GET_FLAG(&huart2, UART_FLAG_ORE) != RESET) {
        __HAL_UART_CLEAR_OREFLAG(&huart2);
    }
    // ------------------------------------------------

// NẾU BẬT CÔNG TẮC CÓ HỆ ĐIỀU HÀNH
	OSIntExit();
	
}

// nhóm hàm đóng gói gửi dữ liệu theo giao thức khung dữ liệu ẩn danh lên ANO 




/**
 * Đóng gói và gửi Quaternion (Tứ số) lên ANO - ID 0x04
 */
void Send_QuaBUFF(void)
{
	uint8_t i;
	uint8_t sumcheck = 0; // checksum đơn giản bằng tổng tất cả byte trong khung dữ liệu
	uint8_t addcheck = 0; // addcheck là tổng tích lũy của checksum, dùng để tăng cường độ tin cậy của khung dữ liệu
	uint8_t BUFF[15]; // khung dữ liệu sẽ có cấu trúc như sau: [Header1][Header2][DataType][DataLength][Data...][Checksum][Addcheck]
	// check lai xem khung du lieu co dung chuan hay khong, neu khong thi sua lai cho dung
	BUFF[0] = 0xAA; // Header1: Byte đầu tiên của khung dữ liệu, dùng để đánh dấu bắt đầu khung dữ liệu
	BUFF[1] = 0xFF; // Header2: Byte thứ hai của khung dữ liệu, dùng để đánh dấu loại khung dữ liệu (ở đây ta dùng
	BUFF[2] = 0x00; // DataType: Byte thứ ba của khung dữ liệu, dùng để xác định loại dữ liệu được gửi (ở đây ta dùng 0x00 để đại diện cho dữ liệu quaternion)
	BUFF[3] = 9;   // DataLength: Byte thứ tư của kh

	int16_t t = (int16_t)(q0 * 10000.0f);
    BUFF[4] = t & 0xFF;            // byte thấp của q0
	BUFF[5] = (t >> 8) & 0xFF;     // byte cao của q0	

	t = (int16_t)(q1 * 10000.0f);
	BUFF[6] = t & 0xFF;
    BUFF[7] = (t >> 8) & 0xFF;
    
	t = (int16_t)(q2 * 10000.0f);
	BUFF[8] = t & 0xFF;
    BUFF[9] = (t >> 8) & 0xFF;
    
	t = (int16_t)(q3 * 10000.0f);
	BUFF[10] = t & 0xFF;
    BUFF[11] = (t >> 8) & 0xFF;
	
	BUFF[12] = 0; // Byte đệm trạng thái (Bắt buộc phải có với ID 0x04)
	
    // Tính toán Checksum khép kín (bảo vệ khung truyền)
	for(i = 0; i < BUFF[3] + 4; i++) 
	{
		sumcheck += BUFF[i];
		addcheck += sumcheck;
	}
	BUFF[13] = sumcheck;	
	BUFF[14] = addcheck;
	
    // Đẩy 15 byte ra ngoại vi UART
	UART2_Send_Array(BUFF, 15);


}	

// =========================================================================
// 1. HÀM GỬI GÓC EULER LÊN ANO (ID: 0x03) - Dùng để xem mô hình 3D xoay
// =========================================================================
// hàm này đúng rồi không được sửa nữa 
void Send_EulerBUFF(void) {
    uint8_t i;
    uint8_t sumcheck = 0;
    uint8_t BUFF[17]; // 2 Header + 1 ID + 1 LEN + 12 Data + 1 SUM = 17 byte

    // 1. Header đúng chuẩn trong ảnh của bạn (AAAA)
    BUFF[0] = 0xAA; 
    BUFF[1] = 0xAA; 
    
    // 2. Function Word (ID) = 0x01 (Dựa theo ảnh 1)
    BUFF[2] = 0x01; 
    
    // 3. Data Length = 12 byte (2 ROL + 2 PIT + 2 YAW + 4 ALT + 1 MODE + 1 ARMED)
    BUFF[3] = 12;    

    // SỬA LỖI RACE CONDITION: Sao chép struct 'angle' vào một biến cục bộ
    // bên trong một vùng tranh chấp (critical section) để đảm bảo dữ liệu nhất quán,
    // không bị Task_Angel ghi đè lên giữa chừng khi đang đọc.
    Angle local_angle;
    CPU_SR_ALLOC();
    CPU_CRITICAL_ENTER();
    local_angle = angle;
    CPU_CRITICAL_EXIT();

    // 4. Dữ liệu (Nhân 100 theo quy định)
    int16_t roll  = (int16_t)(local_angle.roll * 100.0f);
    int16_t pitch = (int16_t)(local_angle.pitch * 100.0f);
    int16_t yaw   = (int16_t)(local_angle.yaw * 100.0f);
    
#if DEBUG_BROOMSTICK == 1
    // Quay lại tune Kp vòng trong của Roll, gửi lên ANO (Nhân 100)
    int32_t alt   = (int32_t)(rollInner.Kp * 100.0f);
#else
    // Chuyển sang hiển thị Kp vòng ngoài của Pitch (pitchOuter.Kp) lên ANO.
    int32_t alt   = (int32_t)(pitchOuter.Kp * 100.0f);
#endif

    // SỬA LỖI TẠI ĐÂY: Phần mềm ANO yêu cầu Big Endian (Byte CAO đi trước, Byte THẤP đi sau)
    BUFF[4] = (roll >> 8) & 0xFF;   // High Byte
    BUFF[5] = roll & 0xFF;          // Low Byte
    
    BUFF[6] = (pitch >> 8) & 0xFF;
    BUFF[7] = pitch & 0xFF;
    
    BUFF[8] = (yaw >> 8) & 0xFF;
    BUFF[9] = yaw & 0xFF;
    
    // Altitude là int32_t (Cần 4 byte, Big Endian)
    BUFF[10] = (alt >> 24) & 0xFF;
    BUFF[11] = (alt >> 16) & 0xFF;
    BUFF[12] = (alt >> 8) & 0xFF;
    BUFF[13] = alt & 0xFF;
    
    BUFF[14] = 0; // FLY_MODEL (Chế độ bay)
    BUFF[15] = 1; // ARMED (1: Đã mở khóa, ANO thường yêu cầu = 1 mới cho mô hình hoạt động)

    // 5. Tính Checksum (Theo ảnh chỉ có 1 byte SUM, cộng dồn từ Header đến hết Data)
    for(i = 0; i < 16; i++) {
        sumcheck += BUFF[i];
    }
    BUFF[16] = sumcheck;

    // 6. Gửi qua UART
    UART2_Send_Array(BUFF, 17);
}

void Send_MotorBUFF(void) 
{
	uint8_t i;
	uint8_t sumcheck = 0;
	uint8_t addcheck = 0;
	uint8_t BUFF[14];
	
	BUFF[0] = 0xAA; BUFF[1] = 0xFF; BUFF[2] = 0x20;
	BUFF[3] = 8; // Chiều dài: 4 kênh * 2 byte = 8 byte
    
    // SỬ DỤNG MACRO CỦA HAL ĐỂ ĐỌC GIÁ TRỊ THANH GHI COMPARE (PWM)
	uint16_t t = __HAL_TIM_GET_COMPARE(&htim3, TIM_CHANNEL_1);
	BUFF[4] = t & 0xFF; BUFF[5] = (t >> 8) & 0xFF;
    
	t = __HAL_TIM_GET_COMPARE(&htim3, TIM_CHANNEL_2);
	BUFF[6] = t & 0xFF; BUFF[7] = (t >> 8) & 0xFF;
    
	t = __HAL_TIM_GET_COMPARE(&htim3, TIM_CHANNEL_3);
	BUFF[8] = t & 0xFF; BUFF[9] = (t >> 8) & 0xFF;
    
	t = __HAL_TIM_GET_COMPARE(&htim3, TIM_CHANNEL_4);
	BUFF[10] = t & 0xFF; BUFF[11] = (t >> 8) & 0xFF;
	
    // Tính toán mã bảo vệ Checksum
	for(i = 0; i < BUFF[3] + 4; i++) {
		sumcheck += BUFF[i];
		addcheck += sumcheck;
	}
	BUFF[12] = sumcheck;	
	BUFF[13] = addcheck;
	
    // Gửi đi
	UART2_Send_Array(BUFF, 14);
}


/**
 * Đóng gói dữ liệu IMU phụ trợ (La bàn, Khí áp kế, Nhiệt độ) - ID 0x02
 * Đóng gói RAW DATA cảm biến lên ANO (ID: 0x02) - Phục vụ tính Offset/Scale
 */
void Send_IMUBUFF(void) 
{
    uint8_t i;
    uint8_t sumcheck = 0;
    uint8_t BUFF[23]; // 2 Header + 1 ID + 1 LEN + 18 Data + 1 SUM = 23 byte
    
    BUFF[0] = 0xAA; 
    BUFF[1] = 0xAA; // Header chuẩn của ANO
    BUFF[2] = 0x02; // ID gói SENSORS (IMU)
    BUFF[3] = 18;   // Data Length = 18 byte (3 Acc + 3 Gyro + 3 Mag) x 2 byte
    
    // 1. Gia tốc thô (Raw Accel) - Big Endian
    BUFF[4] = (Acel[0] >> 8) & 0xFF; BUFF[5] = Acel[0] & 0xFF;
    BUFF[6] = (Acel[1] >> 8) & 0xFF; BUFF[7] = Acel[1] & 0xFF;
    BUFF[8] = (Acel[2] >> 8) & 0xFF; BUFF[9] = Acel[2] & 0xFF;
    
    // 2. Con quay thô (Raw Gyro) - Big Endian
    BUFF[10] = (Gyro[0] >> 8) & 0xFF; BUFF[11] = Gyro[0] & 0xFF;
    BUFF[12] = (Gyro[1] >> 8) & 0xFF; BUFF[13] = Gyro[1] & 0xFF;
    BUFF[14] = (Gyro[2] >> 8) & 0xFF; BUFF[15] = Gyro[2] & 0xFF;
    
    // 3. La bàn thô (Raw Mag) - Big Endian
    BUFF[16] = (Mag[0] >> 8) & 0xFF; BUFF[17] = Mag[0] & 0xFF;
    BUFF[18] = (Mag[1] >> 8) & 0xFF; BUFF[19] = Mag[1] & 0xFF;
    BUFF[20] = (Mag[2] >> 8) & 0xFF; BUFF[21] = Mag[2] & 0xFF;
    
    // 4. Tính Checksum (Cộng dồn từ BUFF[0] đến BUFF[21])
    for(i = 0; i < 22; i++) {
        sumcheck += BUFF[i];
    }
    BUFF[22] = sumcheck;

    // Gửi ra UART2
    UART2_Send_Array(BUFF, 23);
}

/**
 * @brief Truyền tốc độ thực tế của 4 động cơ lên phần mềm ANO theo giao thức V4.01.
 * @param m1, m2, m3, m4: Tốc độ động cơ (0 - 1000).
 * @note Để hiển thị đúng trên ANO, thứ tự nên là: (Front-Left, Front-Right, Rear-Left, Rear-Right).
 *       Dựa trên PID.c, lời gọi sẽ là: ANO_Send_Motor_Speed(motor4, motor1, motor3, motor2);
 */
void ANO_Send_Motor_Speed(uint16_t m1, uint16_t m2, uint16_t m3, uint16_t m4) {
    static uint8_t data_frame[13]; // Static để có thể dùng an toàn với DMA sau này
    uint8_t sum = 0;

    // 1. Header & Function Word
    data_frame[0] = 0xAA;
    data_frame[1] = 0xAA;
    data_frame[2] = 0x06; // ID cho Motor PWM
    data_frame[3] = 0x08; // Độ dài 8 byte dữ liệu

    // 2. Gán dữ liệu (Lưu ý: ANO V4.01 dùng Big Endian - Byte cao gửi trước)
    data_frame[4] = (uint8_t)(m1 >> 8);
    data_frame[5] = (uint8_t)(m1 & 0xFF);
    
    data_frame[6] = (uint8_t)(m2 >> 8);
    data_frame[7] = (uint8_t)(m2 & 0xFF);
    
    data_frame[8] = (uint8_t)(m3 >> 8);
    data_frame[9] = (uint8_t)(m3 & 0xFF);
    
    data_frame[10] = (uint8_t)(m4 >> 8);
    data_frame[11] = (uint8_t)(m4 & 0xFF);

    // 3. Tính SUM (Cộng từ data_frame[0] đến [11])
    for(uint8_t i = 0; i < 12; i++) {
        sum += data_frame[i];
    }
    data_frame[12] = sum;

    // 4. Gửi qua UART2 (đã xác nhận từ project)
    // Nếu bạn cấu hình DMA cho USART2 TX trong CubeMX, hãy đổi dòng dưới thành:
    // HAL_UART_Transmit_DMA(&huart2, data_frame, 13);
    HAL_UART_Transmit(&huart2, data_frame, 13, 100); 
}



/**
 * @brief Truyền dữ liệu thô (RAW) lên phần mềm MotionCal để hiệu chuẩn
 * @note Chuẩn giao thức: "Raw:ax,ay,az,gx,gy,gz,mx,my,mz\r\n"
 */
void Send_MotionCal_Data(void)
{
    printf("Raw:%d,%d,%d,%d,%d,%d,%d,%d,%d\r\n", 
           Acel[0], Acel[1], Acel[2], 
           Gyro[0], Gyro[1], Gyro[2], 
           Mag[0], Mag[1], Mag[2]);
}
