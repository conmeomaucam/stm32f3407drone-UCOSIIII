#ifndef BMP180_H_
#define BMP180_H_

#include "main.h"
#include <math.h>

#define BMP180_ADDR 0x77 << 1

// Calibration data
typedef struct {
    int16_t AC1, AC2, AC3;
    uint16_t AC4, AC5, AC6;
    int16_t B1, B2;
    int16_t MB, MC, MD;
} BMP180_Calibration_t;

uint8_t BMP180_Init(I2C_HandleTypeDef *hi2c);
float BMP180_GetTemperature(I2C_HandleTypeDef *hi2c);
float BMP180_GetPressure(I2C_HandleTypeDef *hi2c, int oss);
int32_t BMP180_Read_UT(I2C_HandleTypeDef *hi2c);
int32_t BMP180_Read_UP(I2C_HandleTypeDef *hi2c, int oss);

#endif /* BMP180_H_ */