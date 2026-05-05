#ifndef __CALIBRATION_H_
#define __CALIBRATION_H_

typedef struct cali{
	float Ox, Sx, Oy, Sy, Oz, Sz;
}cali;

//1. 0x , 0y , 0z  (sai so tinh ) dang nhe neu nam im tren mat phang thi bang 0 nhung no khong bang 0 => goi day la sai so tinh 
//2. Sx ,Sy , SZ he so ty le scale cua cac truc , neu nam im tren mat phang thi bang 1 nhung no khong bang 1 => goi day la sai so ty le scale
// dang de la 1.0f 
extern cali accCali;   //  luu do lenh cua gia toc ke va he so scale 
extern cali gyroCali;  // luu do lenh cua con quay ke va he so scale
extern cali magCali;   // luu do lenh cua tu tu ke va he so scale
extern uint8_t gyroOffset, accOffset, pressOffset;// 1: dang tinh sai so , 0: da tinh xong sai so


extern float K_PRESS_TO_HIGH; // khí áp chuyển thành độ cao, vì tỷ lệ khác nhau ở các khu vực khác nhau, nên không đặt thành macro

void Open_Calib(void);      // mo chuc nang tinh sai so
uint8_t Calib_Status(void); // tra ve trang thai tinh sai so , 1: dang tinh sai so , 0: da tinh xong sai so
void MPU6050_Offset(void);  // tinh sai so cua MPU6050 , chi tinh sai so cua gia toc ke va con quay ke , khong tinh sai so cua tu tu ke
void PrepareData(void);     // chuan bi du lieu cho viec tinh sai so , tinh sai so cua gia toc ke va con quay ke thi can 100 lan lay du lieu , tinh sai so cua tu tu ke thi can 50 lan lay du lieu

#endif
