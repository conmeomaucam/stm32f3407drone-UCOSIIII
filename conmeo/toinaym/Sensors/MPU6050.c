#include "MPU6050_Reg.h"
#include "MPU6050.h"
#include "stm32f4xx_hal.h"
#include  "main.h"

#include "includes.h"

extern OS_MUTEX IICMutex; // Mutex để bảo vệ bus I2C


extern  I2C_HandleTypeDef hi2c1;

// Thư viện HAL yêu cầu địa chỉ I2C phải ở định dạng 8-bit (bao gồm 7 bit địa chỉ + 1 bit R/W).
// Vậy nên ta lấy địa chỉ gốc 0x68 dịch trái 1 bit để thành 0xD0.
#define MPU6050_ADDR   (MPU6050_Address << 1)  // Địa chỉ I2C của MPU6050 (đã dịch trái 1 bit)

// Khai báo extern để báo cho trình biên dịch biết: các mảng này đã được tạo ở file khác (thường là main.c),
// giờ tôi chỉ lấy sang đây để lưu kết quả vào thôi.

extern int16_t  Acel[3], Gyro[3], Mag[3];  // Fix: phai la int16_t cho dung voi khai bao trong main.c
extern float  Temperature; // bien luu nhiet do chip


/* USER CODE BEGIN 0 */

// Hàm tạo 9 xung clock để thông bus I2C khi bị treo
void I2C_Bus_Recovery(void) {
    GPIO_InitTypeDef GPIO_InitStruct = {0};

    printf("\r\n[CẢNH BÁO] Phat hien treo I2C. Dang tien hanh giai cuu bus...\r\n");

    // 1. Tạm thời tắt phần cứng I2C1
    HAL_I2C_DeInit(&hi2c1);

    // 2. Bật xung nhịp cho bọt B (nếu chưa bật)
    __HAL_RCC_GPIOB_CLK_ENABLE();

    // 3. Cấu hình lại chân PB6 (SCL) và PB7 (SDA) thành GPIO Output (Chế độ Open-Drain)
    // CHÚ Ý: Bắt buộc dùng Open-Drain (OD) để không gây chập cháy khi Slave đang kéo xuống thấp
    GPIO_InitStruct.Pin = GPIO_PIN_6 | GPIO_PIN_7;
    GPIO_InitStruct.Mode = GPIO_MODE_OUTPUT_OD; 
    GPIO_InitStruct.Pull = GPIO_PULLUP;
    GPIO_InitStruct.Speed = GPIO_SPEED_FREQ_HIGH;
    HAL_GPIO_Init(GPIOB, &GPIO_InitStruct);

    // Đưa cả SCL và SDA lên mức CAO (Idle state)
    HAL_GPIO_WritePin(GPIOB, GPIO_PIN_6, GPIO_PIN_SET); // SCL = 1
    HAL_GPIO_WritePin(GPIOB, GPIO_PIN_7, GPIO_PIN_SET); // SDA = 1
    HAL_Delay(1);

    // 4. Bơm tối đa 9 xung clock vào chân SCL (PB6)
    for (int i = 0; i < 9; i++) {
        // Đọc thử chân SDA (PB7). Nếu Slave đã nhả (SDA = 1) thì dừng bơm ngay!
        if (HAL_GPIO_ReadPin(GPIOB, GPIO_PIN_7) == GPIO_PIN_SET) {
            printf("-> Slave da nha bus o xung thu %d!\r\n", i + 1);
            break; 
        }
        
        // Tạo 1 xung clock: SCL LOW -> SCL HIGH
        HAL_GPIO_WritePin(GPIOB, GPIO_PIN_6, GPIO_PIN_RESET); // Kéo SCL xuống 0
        HAL_Delay(1); 
        HAL_GPIO_WritePin(GPIOB, GPIO_PIN_6, GPIO_PIN_SET);   // Kéo SCL lên 1
        HAL_Delay(1);
    }

    // 5. Tạo tín hiệu STOP (Giao thức I2C quy định: SCL đang CAO, SDA kéo từ THẤP lên CAO)
    HAL_GPIO_WritePin(GPIOB, GPIO_PIN_7, GPIO_PIN_RESET); // SDA = 0
    HAL_Delay(1);
    HAL_GPIO_WritePin(GPIOB, GPIO_PIN_6, GPIO_PIN_SET);   // SCL = 1
    HAL_Delay(1);
    HAL_GPIO_WritePin(GPIOB, GPIO_PIN_7, GPIO_PIN_SET);   // SDA = 1 (Tạo sườn lên cho SDA -> STOP)
    HAL_Delay(1);

    // 6. Trả lại cấu hình Alternate Function (I2C) cho 2 chân PB6, PB7
    GPIO_InitStruct.Pin = GPIO_PIN_6 | GPIO_PIN_7;
    GPIO_InitStruct.Mode = GPIO_MODE_AF_OD;
    GPIO_InitStruct.Pull = GPIO_PULLUP;
    GPIO_InitStruct.Speed = GPIO_SPEED_FREQ_VERY_HIGH;
    GPIO_InitStruct.Alternate = GPIO_AF4_I2C1; // Dòng F4 dùng AF4 cho bộ I2C1
    HAL_GPIO_Init(GPIOB, &GPIO_InitStruct);

    // 7. Khởi tạo lại phần cứng I2C1
    HAL_I2C_Init(&hi2c1);
    
    printf("[THÀNH CÔNG] Da khoi phuc I2C1.\r\n");
}

/* USER CODE END 0 */

void MPU6050_WriteReg(uint8_t reg, uint8_t data)
{
	// HAL_I2C_Mem_Write là hàm ghi dữ liệu vào thiết bị có cấu trúc bộ nhớ (như EEPROM hay Cảm biến).
    // Các tham số:
    // 1. &hi2c1: Con trỏ trỏ tới bộ I2C1 phần cứng.
    // 2. MPU6050_ADDR: Địa chỉ I2C 8-bit của cảm biến.
    // 3. reg: Địa chỉ của thanh ghi bên trong cảm biến mà ta muốn ghi vào.
    // 4. I2C_MEMADD_SIZE_8BIT: Báo cho STM32 biết địa chỉ thanh ghi (reg) có kích thước 1 byte (8-bit).
    // 5. &data: Con trỏ trỏ tới địa chỉ chứa dữ liệu cần ghi.
    // 6. 1: Số lượng byte muốn ghi (ở đây ta chỉ ghi 1 byte).
    // 7. Timeout 100ms để chống treo cứng hệ thống khi lỏng dây.
	HAL_I2C_Mem_Write(&hi2c1, MPU6050_ADDR, reg, I2C_MEMADD_SIZE_8BIT, &data, 1, 100);
}

uint8_t MPU6050_ReadReg(uint8_t reg)
{
	uint8_t data = 0;
	HAL_I2C_Mem_Read(&hi2c1, MPU6050_ADDR, reg, I2C_MEMADD_SIZE_8BIT, &data, 1, 100);
	return data; // trả về giá trị đã đọc được từ thanh ghi reg của MPU6050
}

void MPU6050_Init(void)
{
	// Để khởi tạo MPU6050, ta cần viết một số giá trị vào các thanh ghi cấu hình của nó. Dưới đây là một ví dụ về cách khởi tạo cơ bản cho MPU6050:

	
    // xử lý hàm trễ Delay dựa trên môi trường hoạt động 

  //  OS_ERR err; // Biến cục bộ: Lưu mã lỗi của hệ điều hành uC/OS-II



  //  OSTimeDlyHMSM(0, 0, 0, 50, OS_OPT_TIME_HMSM_STRICT, &err);


  HAL_Delay(50); 
  
	

	// 2. Kích hoạt cảm biến khỏi chế độ ngủ
    MPU6050_WriteReg(MPU6050_PWR_MGMT_1, 0x00);
    MPU6050_WriteReg(MPU6050_PWR_MGMT_2, 0x00);

    // 3. Tần số lấy mẫu = Tần số tối đa (1kHz)
    MPU6050_WriteReg(MPU6050_SMPLRT_DIV, 0x00);

    // 4. Bật bộ lọc số DLPF (Digital Low Pass Filter) phần cứng.
    // Đây là bước  quan trọng nhất để cân bằng giữa việc lọc nhiễu và giảm độ trễ.
    //
    // - Lọc quá yếu (ví dụ 0x00: 256Hz): Độ trễ gần như bằng 0, nhưng nhiễu tần số cao
    //   từ motor sẽ tràn vào bộ PID, làm cho khâu D (Derivative) hoạt động sai,
    //   gây ra hiện tượng motor nóng, kêu rít và rung tần số cao.
    //
    // - Lọc quá mạnh (ví dụ 0x05: 10Hz): Cắt được nhiều nhiễu, nhưng gây ra độ trễ lớn (~13.4ms).
    //   Bộ PID nhận dữ liệu "cũ", phản ứng trễ pha và tự gây ra dao động "lắc lư"
    //   mà bạn không thể tune được. Đây chính là vấn đề bạn đang gặp phải.
    //
    // => GIẢI PHÁP CÂN BẰNG (HÀI HÒA NHẤT):
    //    Sử dụng giá trị 0x03. Cấu hình này cho băng thông 44Hz (Gyro) và 42Hz (Accel).
    //    - Độ trễ giảm mạnh xuống chỉ còn ~4.8ms, đủ nhanh để PID phản ứng kịp thời.
    //    - Vẫn lọc được phần lớn nhiễu tần số cao từ motor.
    //    - Phần nhiễu còn lại sẽ được xử lý bởi bộ lọc phần mềm trong app_main.c.
    //
    // Đây là cấu hình "tiêu chuẩn vàng" để bắt đầu tuning cho drone.
    MPU6050_WriteReg(MPU6050_CONFIG, 0x03);

    // 5. Cấu hình Gyro (SỬA LẠI THÀNH 0x18)
    // 0x18: Dải đo ±2000°/s. BẮT BUỘC phải dùng dải này để khớp với phép chia 16.4f
    MPU6050_WriteReg(MPU6050_GYRO_CONFIG, 0x18);

    // 6. Cấu hình Accel (Giữ nguyên 0x00)
    // 0x00: Dải đo ±2g. Khớp với phép chia 16384.0f
    MPU6050_WriteReg(MPU6050_ACCEL_CONFIG, 0x00);

    // 7. Cấu hình I2C Bypass (Cho phép CPU giao tiếp thẳng với La bàn HMC5883L nếu có)
    MPU6050_WriteReg(MPU6050_INT_PIN_CFG, 0x02);
    MPU6050_WriteReg(MPU6050_USER_CTRL, 0x00);
	
}


/*============================================================================*/
/* HÀM 1: KIỂM TRA ĐỊA CHỈ CHIP (GET ID)                                      */
/*============================================================================*/
/**
 * @brief  Đọc thanh ghi WHO_AM_I (0x75) để xem chip có sống không.
 * @retval ID của chip (Mặc định chuẩn của MPU6050 trả về là 0x68 hoặc 104)
 */



uint8_t MPU6050_GetID(void)
{
	uint8_t ID = 0 ; 

	// Cú pháp HAL_I2C_Mem_Read:
    // &hi2c1      : Kênh I2C đang dùng
    // MPU6050_ADDR: Địa chỉ của cảm biến (0xD0)
    // 0x75        : Địa chỉ thanh ghi WHO_AM_I cần đọc
    // 1           : Kích thước địa chỉ thanh ghi (1 byte)
    // &chip_id    : Con trỏ trỏ tới biến sẽ chứa dữ liệu đọc về
    // 1           : Số lượng byte muốn đọc về (1 byte)
    // 100         : Thời gian chờ tối đa (Timeout 100ms), quá hạn sẽ báo lỗi

    HAL_I2C_Mem_Read(&hi2c1, MPU6050_ADDR, MPU6050_WHO_AM_I, I2C_MEMADD_SIZE_8BIT, &ID, 1, 100);

	return ID ; 
}



void MPU6050_GetData(void)
{


	uint8_t Rec_Data[14]; // Mảng tạm chứa 14 byte dữ liệu thô đọc từ thanh ghi

    /*------------------------------------------------------------------------
     * LỚP BẢO VỆ 1: CHỐNG XUNG ĐỘT ĐA NHIỆM (RTOS MUTEX)
     *------------------------------------------------------------------------*/
    OS_ERR err; // Biến cục bộ để lưu mã lỗi từ các hàm của uC/OS.
    // Xin quyền sử dụng đường truyền I2C1. Nếu một Task khác (ví dụ: đọc khí áp kế)
    // đang dùng bus I2C, Task này sẽ bị block (ngủ) cho đến khi bus được giải phóng.
    // Điều này đảm bảo các giao tiếp I2C không bị xen kẽ, gây hỏng dữ liệu.
    OSMutexPend(&IICMutex, 0, OS_OPT_PEND_BLOCKING, NULL, &err);
    // Trong một ứng dụng thực tế, bạn nên kiểm tra `err` để xử lý nếu không lấy được Mutex.


    /*------------------------------------------------------------------------
     * LỚP BẢO VỆ 2: CHỐNG NHIỄU PHẦN CỨNG (HAL TIMEOUT & CHECK)
     *------------------------------------------------------------------------*/
    // Đọc 14 byte dữ liệu (Accel, Temp, Gyro). Timeout 100ms là an toàn nhất.
    if (HAL_I2C_Mem_Read(&hi2c1, MPU6050_ADDR, 0x3B, 1, Rec_Data, 14, 100) == HAL_OK) {
        
        // LƯU Ý: Việc ghi vào các biến toàn cục Acel, Gyro ở đây cũng có thể tạo ra race condition
        // nếu một task khác đọc các biến này trong lúc chúng đang được cập nhật.
        // Để an toàn tuyệt đối, nên sử dụng thêm một cơ chế bảo vệ (ví dụ: semaphore hoặc critical section)
        // giữa Task ghi (MPU6050_GetData) và Task đọc (ví dụ: Task_Mahony).

        // 1. Dữ liệu Gia tốc (Accel) - Trục X, Y, Z
        Acel[0] = (int16_t)(Rec_Data[0] << 8 | Rec_Data[1]);
        Acel[1] = (int16_t)(Rec_Data[2] << 8 | Rec_Data[3]);
        Acel[2] = (int16_t)(Rec_Data[4] << 8 | Rec_Data[5]);

        // 2. Dữ liệu Nhiệt độ
        int16_t tempRaw = (int16_t)(Rec_Data[6] << 8 | Rec_Data[7]);
        Temperature = (float)tempRaw / 340.0f + 36.53f;

        // 3. Dữ liệu Vận tốc góc (Gyro) - Trục X, Y, Z
        Gyro[0] = (int16_t)(Rec_Data[8]  << 8 | Rec_Data[9]);
        Gyro[1] = (int16_t)(Rec_Data[10] << 8 | Rec_Data[11]);
        Gyro[2] = (int16_t)(Rec_Data[12] << 8 | Rec_Data[13]);
    }
    else 
    {
        printf("Loi I2C khi doc du lieu tu MPU6050!\r\n");
        I2C_Bus_Recovery();
        // CẤP CỨU MPU6050: Sau khi bus thông, phải cấu hình lại toàn bộ cảm biến
        // vì nó có thể đã bị reset hoặc vào trạng thái không xác định.
        MPU6050_Init();
    }

    // Giải phóng bus I2C để các Task khác có thể sử dụng.
    // Đây là bước cực kỳ quan trọng, nếu quên, các task khác sẽ bị treo vĩnh viễn.
    OSMutexPost(&IICMutex, OS_OPT_POST_NONE, &err);
}
