#ifndef FLASH_EEPROM_H
#define FLASH_EEPROM_H

#include "stm32f4xx_hal.h"

/**
 * @brief Định nghĩa vùng nhớ Flash để sử dụng làm nơi lưu trữ.
 * @note  Đối với STM32F401RE (512KB Flash), Sector 7 là sector cuối cùng, có dung lượng 128KB.
 *        Đây là lựa chọn an toàn nhất để tránh bị chương trình chính ghi đè.
 */
#define FLASH_STORAGE_SECTOR        FLASH_SECTOR_7
#define FLASH_STORAGE_START_ADDRESS ((uint32_t)0x08060000)

// Định nghĩa địa chỉ cho hệ số LPF Alpha. Mỗi giá trị float chiếm 4 byte.
#define ADDR_LPF_ALPHA             (FLASH_STORAGE_START_ADDRESS)

// Mở rộng thêm các địa chỉ lưu trữ khác (mỗi biến cách nhau 4 byte)
#define ADDR_PID_ROLL_KP           (FLASH_STORAGE_START_ADDRESS + 4)
#define ADDR_PID_ROLL_KI           (FLASH_STORAGE_START_ADDRESS + 8)
#define ADDR_PID_ROLL_KD           (FLASH_STORAGE_START_ADDRESS + 12)


HAL_StatusTypeDef Flash_EEPROM_Read_Float(uint32_t address, float* data);
HAL_StatusTypeDef Flash_EEPROM_Write_Float(uint32_t address, float data);


#endif // FLASH_EEPROM_H