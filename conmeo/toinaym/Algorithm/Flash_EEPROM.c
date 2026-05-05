#include "Flash_EEPROM.h"

// Hỗ trợ lưu trữ tối đa 16 giá trị 32-bit (64 bytes đầu tiên của Sector). 
// Nếu sau này muốn lưu nhiều biến hơn, bạn có thể tăng giá trị này lên.
#define FLASH_CACHE_SIZE 16 

/**
 * @brief  Đọc 1 giá trị float từ bộ nhớ Flash
 * @param  address Địa chỉ cần đọc (phải chia hết cho 4)
 * @param  data Con trỏ để lưu dữ liệu đọc được
 * @retval HAL_StatusTypeDef Trạng thái của thao tác đọc
 */
HAL_StatusTypeDef Flash_EEPROM_Read_Float(uint32_t address, float* data)
{
    if (data == NULL) {
        return HAL_ERROR;
    }

    // Đọc nguyên bản 32-bit từ thanh ghi Flash
    uint32_t raw_data = *(__IO uint32_t*)address;
    
    // Kiểm tra xem vùng nhớ có đang trống không (trạng thái sau khi xóa là 0xFFFFFFFF)
    if (raw_data == 0xFFFFFFFF) {
        return HAL_ERROR;
    }

    // Ép kiểu bit một cách an toàn từ uint32_t thành float
    *data = *(float*)&raw_data;
    
    return HAL_OK;
}

/**
 * @brief  Ghi 1 giá trị float vào bộ nhớ Flash, đồng thời bảo toàn các giá trị cũ
 * @param  address Địa chỉ cần ghi (phải chia hết cho 4)
 * @param  data Giá trị float cần ghi
 * @retval HAL_StatusTypeDef Trạng thái của thao tác ghi
 */
HAL_StatusTypeDef Flash_EEPROM_Write_Float(uint32_t address, float data)
{
    FLASH_EraseInitTypeDef EraseInitStruct;
    uint32_t SectorError = 0;
    uint32_t data_cache[FLASH_CACHE_SIZE];
    uint32_t offset;

    // 1. Đọc các giá trị hiện tại trong Flash vào bộ đệm cache (tránh làm mất dữ liệu biến khác)
    for (int i = 0; i < FLASH_CACHE_SIZE; i++) {
        data_cache[i] = *(__IO uint32_t*)(FLASH_STORAGE_START_ADDRESS + i * 4);
    }

    // 2. Cập nhật giá trị float mới vào đúng vị trí trong cache
    offset = (address - FLASH_STORAGE_START_ADDRESS) / 4;
    if (offset < FLASH_CACHE_SIZE) {
        data_cache[offset] = *(uint32_t*)&data;
    } else {
        return HAL_ERROR; // Từ chối ghi nếu địa chỉ vượt quá giới hạn bộ đệm (cache)
    }

    // 3. Mở khóa phần cứng Flash để cho phép thực thi lệnh xóa/ghi
    HAL_FLASH_Unlock();

    // 4. Cấu hình và tiến hành xóa Sector 7 (Sector cuối cùng của STM32F401RE)
    EraseInitStruct.TypeErase = FLASH_TYPEERASE_SECTORS;
    EraseInitStruct.VoltageRange = FLASH_VOLTAGE_RANGE_3; // Nguồn cấp 2.7V - 3.6V
    EraseInitStruct.Sector = FLASH_STORAGE_SECTOR;
    EraseInitStruct.NbSectors = 1;

    if (HAL_FLASHEx_Erase(&EraseInitStruct, &SectorError) != HAL_OK) {
        HAL_FLASH_Lock(); // Khóa lại nếu gặp lỗi để bảo vệ
        return HAL_ERROR;
    }

    // 5. Lần lượt ghi lại toàn bộ dữ liệu từ cache vào Flash
    for (int i = 0; i < FLASH_CACHE_SIZE; i++) {
        if (data_cache[i] != 0xFFFFFFFF) { // Mẹo tối ưu: Chỉ ghi nếu giá trị đó thực sự có dữ liệu
            HAL_FLASH_Program(FLASH_TYPEPROGRAM_WORD, FLASH_STORAGE_START_ADDRESS + i * 4, data_cache[i]);
        }
    }

    // 6. Khóa chức năng Flash lại để chống ghi nhầm ngẫu nhiên
    HAL_FLASH_Lock();

    return HAL_OK;
}