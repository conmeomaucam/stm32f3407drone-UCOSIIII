//=====================================================================================================
// MahonyAHRS.c
//=====================================================================================================
//
// Madgwick's implementation of Mayhony's AHRS algorithm.
// See: http://www.x-io.co.uk/node/8#open_source_ahrs_and_imu_algorithms
//
// Date			Author			Notes
// 29/09/2011	SOH Madgwick    Initial release
// 02/10/2011	SOH Madgwick	Optimised for reduced CPU load
//
//=====================================================================================================

//---------------------------------------------------------------------------------------------------
// Header files

#include "MahonyAHRS.h"
#include <math.h>
#include "includes.h"

//---------------------------------------------------------------------------------------------------
// Definitions
const float PI = 3.1415926535897932384626433f;
const float RAD_TO_DEGREE = 180.0f / PI;
const float DEGREE_TO_RAD = (PI / 180.0f);

// 
const float RAW_TO_RAD = (500.0f / 65536.0f) * DEGREE_TO_RAD;

extern Angle angle;

extern volatile float deltaT;
// SỬA LỖI: Góc phản ứng chậm do Kp quá thấp.
// Kp (Proportional gain) quyết định mức độ hiệu chỉnh của gia tốc kế đối với con quay hồi chuyển.
// Kp quá thấp -> Tin tưởng Gyro quá mức -> Góc bị trễ, phản ứng chậm.
// Kp quá cao -> Tin tưởng Accel quá mức -> Góc bị sai lệch lớn khi di chuyển (do gia tốc thẳng bị nhầm thành trọng lực).
// -> Giữ Kp ở mức thấp (0.5 - 1.0) để ổn định khi di chuyển.
#define twoKpDef	(2.0f * 0.8f)	// Giữ Kp = 0.8 (giá trị đã sửa ở bước trước).

// SỬA LỖI: Góc không hồi về 0 sau khi di chuyển (bị trôi - drift).
// Ki (Integral gain) quyết định tốc độ bộ lọc bù trừ cho sai số tích lũy (bias) của con quay hồi chuyển.
// Ki quá thấp -> Bù trừ drift rất chậm -> Sau khi bay, góc bị lệch và không tự về 0.
// Ki quá cao -> Dễ bị dao động (oscillation).
// -> TĂNG Ki để bù trừ drift nhanh hơn.
#define twoKiDef	(2.0f * 0.05f)	// Tăng Ki từ 0.005 lên 0.05 để chống trôi góc.

//---------------------------------------------------------------------------------------------------
// Variable definitions

volatile float twoKp = twoKpDef;											// 2 * proportional gain (Kp)
volatile float twoKi = twoKiDef;											// 2 * integral gain (Ki)
volatile float q0 = 1.0f, q1 = 0.0f, q2 = 0.0f, q3 = 0.0f;				// quaternion of sensor frame relative to auxiliary frame
volatile float integralFBx = 0.0f,  integralFBy = 0.0f, integralFBz = 0.0f;	// integral error terms scaled by Ki

//---------------------------------------------------------------------------------------------------
// Function declarations

static float invSqrt(float x);

//====================================================================================================
// Functions

//---------------------------------------------------------------------------------------------------
// AHRS algorithm update

void MahonyAHRSupdate(float gx, float gy, float gz, float ax, float ay, float az, float mx, float my, float mz) {
	float recipNorm;
    float q0q0, q0q1, q0q2, q0q3, q1q1, q1q2, q1q3, q2q2, q2q3, q3q3;  
	float hx, hy, bx, bz;
	float halfvx, halfvy, halfvz, halfwx, halfwy, halfwz;
	float halfex, halfey, halfez;
	float qa, qb, qc;

	// Use IMU algorithm if magnetometer measurement invalid (avoids NaN in magnetometer normalisation)
	if((mx == 0.0f) && (my == 0.0f) && (mz == 0.0f)) {
		MahonyAHRSupdateIMU(gx, gy, gz, ax, ay, az);
		return;
	}

	// Compute feedback only if accelerometer measurement valid (avoids NaN in accelerometer normalisation)
	if(!((ax == 0.0f) && (ay == 0.0f) && (az == 0.0f))) {

		// Normalise accelerometer measurement
		recipNorm = invSqrt(ax * ax + ay * ay + az * az);
		ax *= recipNorm;
		ay *= recipNorm;
		az *= recipNorm;     

		// Normalise magnetometer measurement
		recipNorm = invSqrt(mx * mx + my * my + mz * mz);
		mx *= recipNorm;
		my *= recipNorm;    //Vòng đời của các Biến quan trọng nhất 
		mz *= recipNorm;   

        // Auxiliary variables to avoid repeated arithmetic
        q0q0 = q0 * q0;
        q0q1 = q0 * q1;
        q0q2 = q0 * q2;
        q0q3 = q0 * q3;
        q1q1 = q1 * q1;
        q1q2 = q1 * q2;
        q1q3 = q1 * q3;
        q2q2 = q2 * q2;
        q2q3 = q2 * q3;
        q3q3 = q3 * q3;   

        // Reference direction of Earth's magnetic field
        hx = 2.0f * (mx * (0.5f - q2q2 - q3q3) + my * (q1q2 - q0q3) + mz * (q1q3 + q0q2));
        hy = 2.0f * (mx * (q1q2 + q0q3) + my * (0.5f - q1q1 - q3q3) + mz * (q2q3 - q0q1));
        bx = sqrt(hx * hx + hy * hy);
        bz = 2.0f * (mx * (q1q3 - q0q2) + my * (q2q3 + q0q1) + mz * (0.5f - q1q1 - q2q2));

		// Estimated direction of gravity and magnetic field
		halfvx = q1q3 - q0q2;
		halfvy = q0q1 + q2q3;
		halfvz = q0q0 - 0.5f + q3q3;
        halfwx = bx * (0.5f - q2q2 - q3q3) + bz * (q1q3 - q0q2);
        halfwy = bx * (q1q2 - q0q3) + bz * (q0q1 + q2q3);
        halfwz = bx * (q0q2 + q1q3) + bz * (0.5f - q1q1 - q2q2);  
	
		// Error is sum of cross product between estimated direction and measured direction of field vectors
		halfex = (ay * halfvz - az * halfvy) + (my * halfwz - mz * halfwy);
		halfey = (az * halfvx - ax * halfvz) + (mz * halfwx - mx * halfwz);
		halfez = (ax * halfvy - ay * halfvx) + (mx * halfwy - my * halfwx);

		// Compute and apply integral feedback if enabled
		if(twoKi > 0.0f) {
//			integralFBx += twoKi * halfex * (1.0f / sampleFreq);	// integral error scaled by Ki
//			integralFBy += twoKi * halfey * (1.0f / sampleFreq);
//			integralFBz += twoKi * halfez * (1.0f / sampleFreq);
			integralFBx += twoKi * halfex * deltaT;
			integralFBy += twoKi * halfey * deltaT;
			integralFBz += twoKi * halfez * deltaT;
			gx += integralFBx;	// apply integral feedback
			gy += integralFBy;
			gz += integralFBz;
		}
		else {
			integralFBx = 0.0f;	// prevent integral windup
			integralFBy = 0.0f;
			integralFBz = 0.0f;
		}

		// Apply proportional feedback
		gx += twoKp * halfex;
		gy += twoKp * halfey;
		gz += twoKp * halfez;
	}
	
	// Integrate rate of change of quaternion
//	gx *= (0.5f * (1.0f / sampleFreq));		// pre-multiply common factors
//	gy *= (0.5f * (1.0f / sampleFreq));
//	gz *= (0.5f * (1.0f / sampleFreq));
	gx *= (0.5f * deltaT);
	gy *= (0.5f * deltaT);
	gz *= (0.5f * deltaT);
	qa = q0;
	qb = q1;
	qc = q2;
	q0 += (-qb * gx - qc * gy - q3 * gz);
	q1 += (qa * gx + qc * gz - q3 * gy);
	q2 += (qa * gy - qb * gz + q3 * gx);
	q3 += (qa * gz + qb * gy - qc * gx); 
	
	// Normalise quaternion
	recipNorm = invSqrt(q0 * q0 + q1 * q1 + q2 * q2 + q3 * q3);
	q0 *= recipNorm;
	q1 *= recipNorm;
	q2 *= recipNorm;
	q3 *= recipNorm;
	
	angle.yaw = atan2(2.0f * q1 * q2  + 2.0f * q0 * q3, -2.0f * q2 * q2 - 2.0f * q3* q3 + 1.0f) * RAD_TO_DEGREE; 					// yaw
	angle.pitch = asin(-2.0f * q1 * q3 + 2.0f * q0* q2) * RAD_TO_DEGREE; 							    	// pitch
	angle.roll = atan2(2.0f * q2 * q3 + 2.0f * q0 * q1, -2.0f * q1 * q1 - 2.0f * q2* q2 + 1.0f) * RAD_TO_DEGREE; 	// roll

}

//---------------------------------------------------------------------------------------------------
// IMU algorithm update

void MahonyAHRSupdateIMU(float gx, float gy, float gz, float ax, float ay, float az) {
	float recipNorm;
	float halfvx, halfvy, halfvz;
	float halfex, halfey, halfez;
	float qa, qb, qc;

	// Compute feedback only if accelerometer measurement valid (avoids NaN in accelerometer normalisation)
	if(!((ax == 0.0f) && (ay == 0.0f) && (az == 0.0f))) {

		// Normalise accelerometer measurement
		recipNorm = invSqrt(ax * ax + ay * ay + az * az);
		ax *= recipNorm;
		ay *= recipNorm;
		az *= recipNorm;        

		// Estimated direction of gravity and vector perpendicular to magnetic flux
		halfvx = q1 * q3 - q0 * q2;
		halfvy = q0 * q1 + q2 * q3;
		halfvz = q0 * q0 - 0.5f + q3 * q3;
	
		// Error is sum of cross product between estimated and measured direction of gravity
		halfex = (ay * halfvz - az * halfvy);
		halfey = (az * halfvx - ax * halfvz);
		halfez = (ax * halfvy - ay * halfvx);

		// Compute and apply integral feedback if enabled
		if(twoKi > 0.0f) {
//			integralFBx += twoKi * halfex * (1.0f / sampleFreq);	// integral error scaled by Ki
//			integralFBy += twoKi * halfey * (1.0f / sampleFreq);
//			integralFBz += twoKi * halfez * (1.0f / sampleFreq);
			integralFBx += twoKi * halfex * deltaT;	
			integralFBy += twoKi * halfey * deltaT;
			integralFBz += twoKi * halfez * deltaT;
			gx += integralFBx;	// apply integral feedback
			gy += integralFBy;
			gz += integralFBz;
		}
		else {
			integralFBx = 0.0f;	// prevent integral windup
			integralFBy = 0.0f;
			integralFBz = 0.0f;
		}

		// Apply proportional feedback
		gx += twoKp * halfex;
		gy += twoKp * halfey;
		gz += twoKp * halfez;
	}
	
	// Integrate rate of change of quaternion
//	gx *= (0.5f * (1.0f / sampleFreq));		// pre-multiply common factors
//	gy *= (0.5f * (1.0f / sampleFreq));
//	gz *= (0.5f * (1.0f / sampleFreq));
	gx *= (0.5f * deltaT);		// pre-multiply common factors
	gy *= (0.5f * deltaT);
	gz *= (0.5f * deltaT);
	qa = q0;
	qb = q1;
	qc = q2;
	q0 += (-qb * gx - qc * gy - q3 * gz);
	q1 += (qa * gx + qc * gz - q3 * gy);
	q2 += (qa * gy - qb * gz + q3 * gx);
	q3 += (qa * gz + qb * gy - qc * gx); 
	
	// Normalise quaternion
	recipNorm = invSqrt(q0 * q0 + q1 * q1 + q2 * q2 + q3 * q3);
	q0 *= recipNorm;
	q1 *= recipNorm;
	q2 *= recipNorm;
	q3 *= recipNorm;
	
	angle.yaw = atan2(2.0f * q1 * q2  + 2.0f * q0 * q3, -2.0f * q2 * q2 - 2.0f * q3* q3 + 1.0f) * RAD_TO_DEGREE; 					// yaw
	
	// Chống lỗi NaN (Not a Number) khi float vượt quá biên [-1.0, 1.0] của hàm asin
	float sinP = -2.0f * q1 * q3 + 2.0f * q0 * q2;
	if (sinP > 1.0f) sinP = 1.0f; else if (sinP < -1.0f) sinP = -1.0f;
	angle.pitch = asin(sinP) * RAD_TO_DEGREE; 							    	// pitch
	
	angle.roll = atan2(2.0f * q2 * q3 + 2.0f * q0 * q1, -2.0f * q1 * q1 - 2.0f * q2* q2 + 1.0f) * RAD_TO_DEGREE; 	// roll

}

// ==================================================================================
// 描述:
// 必须定义'halfT '为周期的一半，以及滤波器的参数Kp和Ki
// 四元数'q0', 'q1', 'q2', 'q3'定义为全局变量
// 需要在每一个采样周期调用'IMUupdate()'函数
// 陀螺仪数据单位是弧度/秒，加速度计、磁力计的单位无关重要，因为会被规范化
// ==================================================================================
//static float Kp = 2.0f; // 比例常数
//static float Ki = 0.005f; // 积分常数
//static float halfT = 0.0005f; //采样周期的一半，实际halfT由定时器求出
//// static float T = 0.001f; // 采样周期为1ms
//static float exInt = 0, eyInt = 0, ezInt = 0; // 误差积分累计值


// ==================================================================================
// 函数原型：void Attitude_Update(float gx, float gy, float gz, float ax, float ay, float az, float mx, float my, float mz)
// 功        能：互补滤波进行姿态解算
// 输        入：陀螺仪数据及加速度计数据及磁力计数据
// ==================================================================================
//void Attitude_Update(float gx, float gy, float gz, float ax, float ay, float az, float mx, float my, float mz)
//{
//    float norm;
//    float hx, hy, hz, bz, by;
//    float vx, vy, vz, wx, wy, wz;
//    float ex, ey, ez;
//    float q0_last, q1_last, q2_last, q3_last;

//    //空间换时间，提高效率
//    float q0q0 = q0 * q0;
//    float q0q1 = q0 * q1;
//    float q0q2 = q0 * q2;
//    float q0q3 = q0 * q3;
//    float q1q1 = q1 * q1;
//    float q1q2 = q1 * q2;
//    float q1q3 = q1 * q3;
//    float q2q2 = q2 * q2;
//    float q2q3 = q2 * q3;
//    float q3q3 = q3 * q3;

//    //加速度计归一化，这就是为什么之前只要陀螺仪数据进行单位转换
//    norm = invSqrt(ax * ax + ay * ay + az * az);
//    ax = ax * norm;
//    ay = ay * norm;
//    az = az * norm;
//    //计算上一时刻机体坐标系下加速度坐标
//    vx = 2 * (q1q3 - q0q2);
//    vy = 2 * (q0q1 + q2q3);
//    vz = q0q0 - q1q1 - q2q2 + q3q3;

//    //磁力计数据归一化
//    norm = invSqrt(mx * mx + my * my + mz * mz);
//    mx = mx * norm;
//    my = my * norm;
//    mz = mz * norm;
//    //计算地理坐标系下磁力坐标（地理南北极）
//    hx = 2 * mx * (0.5f - q2q2 - q3q3) + 2 * my * (q1q2 - q0q3) + 2 * mz * (q1q3 + q0q2);
//    hy = 2 * mx * (q1q2 + q0q3) + 2 * my * (0.5f - q1q1 - q3q3) + 2 * mz * (q2q3 - q0q1);
//    hz = 2 * mx * (q1q3 - q0q2) + 2 * my * (q2q3 + q0q1) + 2 * mz * (0.5f - q1q1 - q2q2);
//    //（地磁南北极）因为地磁南北极与地理南北极有偏差
//    //bx=0;
//    by = sqrtf((hx * hx) + (hy * hy));
//    bz = hz;
//    //磁力转换回机体坐标系坐标
//    wx = 2 * by * (q1q2 + q0q3) + 2 * bz * (q1q3 - q0q2);
//    wy = 2 * by * (0.5f - q1q1 - q3q3) + 2 * bz * (q0q1 + q2q3);
//    wz = 2 * by * (q2q3 - q0q1) + 2 * bz * (0.5f - q1q1 - q2q2);

//    //误差计算（加速度和磁场强度一起）
//    ex = (ay * vz - az * vy) + (my * wz - mz * wy);
//    ey = (az * vx - ax * vz) + (mz * wx - mx * wz);
//    ez = (ax * vy - ay * vx) + (mx * wy - my * wx);

//    //由定时器获取采样周期的一半
//    halfT = deltaT / 2.0f;

//    //pi运算
//    if (ex != 0.0f && ey != 0.0f && ez != 0.0f) {
//        // 误差积分
//        exInt += ex * Ki * halfT;
//        eyInt += ey * Ki * halfT;
//        ezInt += ez * Ki * halfT;

//        // 角速度补偿
//        gx = gx + Kp * ex + exInt;
//        gy = gy + Kp * ey + eyInt;
//        gz = gz + Kp * ez + ezInt;
//    }

//    // 保存四元数
//    q0_last = q0;
//    q1_last = q1;
//    q2_last = q2;
//    q3_last = q3;
//    // 积分增量运算
//    q0 = q0_last + (-q1_last * gx - q2_last * gy - q3_last * gz) * halfT;
//    q1 = q1_last + (q0_last * gx + q2_last * gz - q3_last * gy) * halfT;
//    q2 = q2_last + (q0_last * gy - q1_last * gz + q3_last * gx) * halfT;
//    q3 = q3_last + (q0_last * gz + q1_last * gy - q2_last * gx) * halfT;

//    // 归一化四元数
//    norm = invSqrt(q0 * q0 + q1 * q1 + q2 * q2 + q3 * q3);
//    q0 = q0 * norm; //w
//    q1 = q1 * norm; //x
//    q2 = q2 * norm; //y
//    q3 = q3 * norm; //z
//}

//---------------------------------------------------------------------------------------------------
// Fast inverse square-root
// See: http://en.wikipedia.org/wiki/Fast_inverse_square_root

static float invSqrt(float x) {
	float halfx = 0.5f * x;
	float y = x;
	long i = *(long*)&y;
	i = 0x5f3759df - (i>>1);
	y = *(float*)&i;
	y = y * (1.5f - (halfx * y * y));
	return y;
}

//====================================================================================================
// END OF CODE
//====================================================================================================

extern int16_t Acel[3], Gyro[3], Mag[3];
extern float acc[3], gyro[3], mag[3];


void Quat_Init(void)
{
    // Euler angles value in the initial state
    float init_Yaw, init_Pitch, init_Roll;
	
	MPU6050_GetData();
	acc[0] = (float)(Acel[0] - accCali.Ox) / 16384.0f;
	acc[1] = (float)(Acel[1] - accCali.Oy) / 16384.0f;
	acc[2] = (float)(Acel[2] + (16384.0f - accCali.Oz)) / 16384.0f;
	gyro[0] = ((float)Gyro[0]) * RAW_TO_RAD - gyroCali.Ox;
	gyro[1] = ((float)Gyro[1]) * RAW_TO_RAD - gyroCali.Oy;
	gyro[2] = ((float)Gyro[2]) * RAW_TO_RAD - gyroCali.Oz;
	
	//QMC5883L_GetData();
	mag[0] = (float)(Mag[0] / 1090.0f);
	mag[1] = (float)(Mag[1] / 1090.0f);
	mag[2] = (float)(Mag[2] / 1090.0f);
	
    
	init_Roll  = 0.0f;
	init_Pitch = 0.0f;
	init_Yaw   = atan2(mag[0] * cos(init_Roll) + mag[1] * sin(init_Roll) * sin(init_Pitch) + mag[2] * sin(init_Roll) * cos(init_Pitch),
					   mag[1] * cos(init_Pitch) - mag[2] * sin(init_Pitch));

	// Quaternion calculation
	q0 = cos(0.5f * init_Roll) * cos(0.5f * init_Pitch) * cos(0.5f * init_Yaw) + sin(0.5f * init_Roll) * sin(0.5f * init_Pitch) * sin(0.5f * init_Yaw);
	q1 = cos(0.5f * init_Roll) * sin(0.5f * init_Pitch) * cos(0.5f * init_Yaw) - sin(0.5f * init_Roll) * cos(0.5f * init_Pitch) * sin(0.5f * init_Yaw);
	q2 = sin(0.5f * init_Roll) * cos(0.5f * init_Pitch) * cos(0.5f * init_Yaw) + cos(0.5f * init_Roll) * sin(0.5f * init_Pitch) * sin(0.5f * init_Yaw);
	q3 = cos(0.5f * init_Roll) * cos(0.5f * init_Pitch) * sin(0.5f * init_Yaw) - sin(0.5f * init_Roll) * sin(0.5f * init_Pitch) * cos(0.5f * init_Yaw);

	// Converting radian to degree
//	init_Roll  = init_Roll * RAW_TO_RAD;
//	init_Pitch = init_Pitch * RAW_TO_RAD;
//	init_Yaw   = init_Yaw * RAW_TO_RAD;

}
