#include "includes.h"
#include <stdint.h>
#include <string.h>
#include "math.h"

/* ==================================================================== */
/* CẤU HÌNH THÔNG SỐ LẤY MẪU HIỆU CHUẨN                                 */
/* ==================================================================== */
#define CALIB_SAMPLES       200     // Số mẫu lấy trung bình cho MPU6050 (Accel & Gyro)
#define PRESS_CALIB_SAMPLES 200    // Số mẫu lấy trung bình cho MS5611 (Baro)


/* ==================================================================== */
/* KHAI BÁO BIẾN NGOẠI LAI (TỪ CÁC FILE CẢM BIẾN)                       */
/* ==================================================================== */

#include "os.h"
#define FLIGHT_FLAG_IMU_CALIBRATED   (OS_FLAGS)(1 << 0) // Bit 0
extern OS_FLAG_GRP g_FlightReadinessFlags;

// Khai báo Acel[3], Gyro[3], Mag[3] bien gia tri tho  
extern int16_t Acel[3], Gyro[3], Mag[3];
extern float Pressure;
// khai bao acc[3], gyro[3], mag[3] de luu gia tri da duoc chuan hoa sau khi tinh sai so
// extern float acc[3], gyro[3], mag[3];


// bien luu tru moc ap suat mat dat va he so chuyen doi sang cao do 
float offsetPress;		 
float K_PRESS_TO_HIGH; 	
//cac co trang thai 
uint8_t gyroOffset = 0 , accOffset = 0 , pressOffset  = 0 ;


// mac dinh ban dau sai so  =0 scale = 1

//cali accCali = {0.011845, 0.973141, 0.019666, 0.996000, 0.636840, 0.915123};
cali accCali = {0.0f, 1.0f, 0.0f, 1.0f, 0.0f, 1.0f};

//cali gyroCali = {-0.010501, 0.0f, -0.006461, 0.0f, 0.002650, 0.0f};
cali gyroCali = {0.0f, 0.0f, 0.0f, 0.0f, 0.0f, 0.0f};

cali magCali = {6.21f, 0.655f, -73.95f, 1.132f, -64.58f, 1.349f};




/**
 * @brief Hàm cốt lõi: Thu thập dữ liệu, tính trung bình và lưu sai số
 * @note  Hàm này được thiết kế không delay (Non-blocking), cần gọi liên tục trong vòng lặp
 */

void PrepareData(void) {
    
    // ---------------------------------------------------------
    // 1. HIỆU CHUẨN GIA TỐC (ACCEL) VÀ CON QUAY (GYRO)
    // ---------------------------------------------------------
	if (accOffset || gyroOffset) {
		static int32_t sumAcc[3] = {0, 0, 0};
		static int32_t sumGyro[3] = {0, 0, 0};
		static uint16_t countIMU = 0;
        
        // Giai đoạn thu thập mẫu
		if(countIMU < CALIB_SAMPLES) {
            // Cộng dồn dữ liệu thô
			for (int j = 0; j < 3; j++) {
				sumAcc[j]  += Acel[j];
				sumGyro[j] += Gyro[j];
			}
			countIMU++;
		} 
        // Giai đoạn chốt sổ và tính trung bình
        else {
            // Tính sai số Gia tốc (Accel Offset)
			accCali.Ox = (float)sumAcc[0] / CALIB_SAMPLES;
			accCali.Oy = (float)sumAcc[1] / CALIB_SAMPLES;
            // SỬA LỖI: Hiệu chuẩn cho trục Z.
            // Giả định trục Z của cảm biến hướng XUỐNG đất (chuẩn của drone, ví dụ MPU6050).
            // Khi đó, nó sẽ đọc giá trị dương khoảng +16384 (tương đương +1G).
            // Cần trừ đi 16384 để offset về 0 khi nằm im.
			accCali.Oz = ((float)sumAcc[2] / (float)CALIB_SAMPLES) - 16384.0f;
			
            // Tính sai số Con quay (Gyro Offset)
            // Lưu ý: Không nhân RAW_TO_RAD ở đây để giữ nguyên đơn vị thô (LSB)
			gyroCali.Ox = (float)sumGyro[0] / CALIB_SAMPLES;
			gyroCali.Oy = (float)sumGyro[1] / CALIB_SAMPLES;
			gyroCali.Oz = (float)sumGyro[2] / CALIB_SAMPLES;
			
            // Dọn dẹp biến để dùng cho lần sau và hạ cờ
            for (int j = 0; j < 3; j++) {
                sumAcc[j] = 0;
                sumGyro[j] = 0;
            }
            countIMU = 0;
			accOffset = 0;
			gyroOffset = 0;

            OS_ERR err_flag;
            // Dựng cờ báo hiệu IMU đã hiệu chuẩn xong
            OSFlagPost(&g_FlightReadinessFlags, FLIGHT_FLAG_IMU_CALIBRATED, OS_OPT_POST_FLAG_SET, &err_flag);
		}
	}
	
    // ---------------------------------------------------------
    // 2. HIỆU CHUẨN ÁP SUẤT VÀ TÍNH HỆ SỐ CAO ĐỘ (BARO)
    // ---------------------------------------------------------
	if (pressOffset) {
		static float sumPress = 0.0f;
		static uint8_t countPress = 0;
        
        // Bỏ qua mẫu đầu tiên phòng trường hợp cảm biến chưa sẵn sàng
		if (countPress == 0 && Pressure == 0.0f) {
            // Đợi đến khi Pressure có dữ liệu thực tế
		} 
        // Giai đoạn thu thập mẫu
        else if (countPress < PRESS_CALIB_SAMPLES) {
			sumPress += Pressure;
            countPress++;
		} 
        // Giai đoạn chốt sổ
        else {
            // Áp suất chuẩn tại mặt đất lúc khởi động
			offsetPress = sumPress / PRESS_CALIB_SAMPLES;
			
			// Công thức Hải trình chuẩn: Tính hệ số K chuyển đổi (Pa sang Mét)
            // d_High = -44300 * pow(p/p_0, -4.256/5.256) * d_Pressure / (5.256 * p_0)
            K_PRESS_TO_HIGH = -44300.0f * pow(offsetPress / 101325.0f, -4.256f / 5.256f) / (5.256f * 101325.0f);
            
            // Dọn dẹp và hạ cờ
            sumPress = 0.0f;
            countPress = 0;
			pressOffset = 0;
		}
	}
}







void Open_Calib(void){
	accOffset = 1;
    gyroOffset = 1;
	pressOffset = 1;
}

uint8_t Calib_Status(void)
{
    return accOffset | gyroOffset  | pressOffset;

}
