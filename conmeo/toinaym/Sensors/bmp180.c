#include "bmp180.h"
#include "os.h" // Include RTOS header for OSTimeDlyHMSM

BMP180_Calibration_t cal_data;

// Helper function to read 16-bit value
static int16_t read_16bit(I2C_HandleTypeDef *hi2c, uint8_t reg) {
    uint8_t buffer[2];
    HAL_I2C_Mem_Read(hi2c, BMP180_ADDR, reg, 1, buffer, 2, 1000);
    return (int16_t)(buffer[0] << 8 | buffer[1]);
}

uint8_t BMP180_Init(I2C_HandleTypeDef *hi2c) {
    // Check device ID
    uint8_t id;
    if (HAL_I2C_Mem_Read(hi2c, BMP180_ADDR, 0xD0, 1, &id, 1, 1000) != HAL_OK) return 1;
    if (id != 0x55) return 1; // 0x55 is the ID for BMP180

    // Read calibration data
    cal_data.AC1 = read_16bit(hi2c, 0xAA);
    cal_data.AC2 = read_16bit(hi2c, 0xAC);
    cal_data.AC3 = read_16bit(hi2c, 0xAE);
    cal_data.AC4 = read_16bit(hi2c, 0xB0);
    cal_data.AC5 = read_16bit(hi2c, 0xB2);
    cal_data.AC6 = read_16bit(hi2c, 0xB4);
    cal_data.B1 = read_16bit(hi2c, 0xB6);
    cal_data.B2 = read_16bit(hi2c, 0xB8);
    cal_data.MB = read_16bit(hi2c, 0xBA);
    cal_data.MC = read_16bit(hi2c, 0xBC);
    cal_data.MD = read_16bit(hi2c, 0xBE);

    return 0;
}

// Private function to read uncompensated temperature
int32_t BMP180_Read_UT(I2C_HandleTypeDef *hi2c) {
    OS_ERR err;
    uint8_t data = 0x2E;
    HAL_I2C_Mem_Write(hi2c, BMP180_ADDR, 0xF4, 1, &data, 1, 1000);
    OSTimeDlyHMSM(0, 0, 0, 5, OS_OPT_TIME_HMSM_STRICT, &err); // Wait for conversion
    return read_16bit(hi2c, 0xF6);
}

// Private function to read uncompensated pressure
int32_t BMP180_Read_UP(I2C_HandleTypeDef *hi2c, int oss) {
    OS_ERR err;
    uint8_t data = 0x34 + (oss << 6);
    HAL_I2C_Mem_Write(hi2c, BMP180_ADDR, 0xF4, 1, &data, 1, 1000);
    switch (oss) {
        case 0: OSTimeDlyHMSM(0, 0, 0, 5, OS_OPT_TIME_HMSM_STRICT, &err); break;
        case 1: OSTimeDlyHMSM(0, 0, 0, 8, OS_OPT_TIME_HMSM_STRICT, &err); break;
        case 2: OSTimeDlyHMSM(0, 0, 0, 14, OS_OPT_TIME_HMSM_STRICT, &err); break;
        case 3: OSTimeDlyHMSM(0, 0, 0, 26, OS_OPT_TIME_HMSM_STRICT, &err); break;
    }
    uint8_t buffer[3];
    HAL_I2C_Mem_Read(hi2c, BMP180_ADDR, 0xF6, 1, buffer, 3, 1000);
    return ((buffer[0] << 16) + (buffer[1] << 8) + buffer[2]) >> (8 - oss);
}

float BMP180_GetTemperature(I2C_HandleTypeDef *hi2c) {
    int32_t ut = BMP180_Read_UT(hi2c);
    int32_t x1, x2, b5;
    float temp;

    x1 = (ut - (int32_t)cal_data.AC6) * ((int32_t)cal_data.AC5) >> 15;
    x2 = ((int32_t)cal_data.MC << 11) / (x1 + (int32_t)cal_data.MD);
    b5 = x1 + x2;
    temp = ((b5 + 8) >> 4) / 10.0f;
    return temp;
}

float BMP180_GetPressure(I2C_HandleTypeDef *hi2c, int oss) {
    int32_t ut, up, x1, x2, x3, b3, b5, b6, p;
    uint32_t b4, b7;

    ut = BMP180_Read_UT(hi2c);
    up = BMP180_Read_UP(hi2c, oss);

    x1 = (ut - (int32_t)cal_data.AC6) * ((int32_t)cal_data.AC5) >> 15;
    x2 = ((int32_t)cal_data.MC << 11) / (x1 + (int32_t)cal_data.MD);
    b5 = x1 + x2;

    b6 = b5 - 4000;
    x1 = ((int32_t)cal_data.B2 * ((b6 * b6) >> 12)) >> 11;
    x2 = ((int32_t)cal_data.AC2 * b6) >> 11;
    x3 = x1 + x2;
    b3 = ((((int32_t)cal_data.AC1 * 4 + x3) << oss) + 2) >> 2;

    x1 = ((int32_t)cal_data.AC3 * b6) >> 13;
    x2 = ((int32_t)cal_data.B1 * ((b6 * b6) >> 12)) >> 16;
    x3 = ((x1 + x2) + 2) >> 2;
    b4 = ((uint32_t)cal_data.AC4 * (uint32_t)(x3 + 32768)) >> 15;
    b7 = ((uint32_t)up - b3) * (50000 >> oss);

    if (b7 < 0x80000000) {
        p = (b7 * 2) / b4;
    } else {
        p = (b7 / b4) * 2;
    }

    x1 = (p >> 8) * (p >> 8);
    x1 = (x1 * 3038) >> 16;
    x2 = (-7357 * p) >> 16;
    p = p + ((x1 + x2 + 3791) >> 4);

    return (float)p;
}