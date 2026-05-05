######################################
# Target & Directories
######################################
TARGET = QUADCOPTER_HAL
DEBUG = 1
OPT = -Og
BUILD_DIR = build

######################################
# Source Files
######################################
C_SOURCES =  \
Core/Src/Flash_EEPROM.c \
Core/Src/app_main.c \
Core/Src/RC_PWM.c \
Core/Src/main.c \
Core/Src/Serial.c \
Core/Src/PWM.c \
Core/Src/tim.c \
Core/Src/gpio.c \
Core/Src/i2c.c \
Core/Src/usart.c \
Algorithm/Calibration.c \
Algorithm/MahoneyAHRS.c \
Algorithm/PID.c \
Sensors/bmp180.c \
Sensors/QMC5883.c \
Sensors/MPU6050.c \
Core/Src/stm32f4xx_it.c \
Core/Src/stm32f4xx_hal_msp.c \
Core/Src/stm32f4xx_hal_timebase_tim.c \
Drivers/STM32F4xx_HAL_Driver/Src/stm32f4xx_hal_tim.c \
Drivers/STM32F4xx_HAL_Driver/Src/stm32f4xx_hal_tim_ex.c \
Core/Src/sysmem.c \
Core/Src/syscalls.c \
Drivers/STM32F4xx_HAL_Driver/Src/stm32f4xx_hal_i2c.c \
Drivers/STM32F4xx_HAL_Driver/Src/stm32f4xx_hal_i2c_ex.c \
Drivers/STM32F4xx_HAL_Driver/Src/stm32f4xx_hal_rcc.c \
Drivers/STM32F4xx_HAL_Driver/Src/stm32f4xx_hal_rcc_ex.c \
Drivers/STM32F4xx_HAL_Driver/Src/stm32f4xx_hal_flash.c \
Drivers/STM32F4xx_HAL_Driver/Src/stm32f4xx_hal_flash_ex.c \
Drivers/STM32F4xx_HAL_Driver/Src/stm32f4xx_hal_flash_ramfunc.c \
Drivers/STM32F4xx_HAL_Driver/Src/stm32f4xx_hal_gpio.c \
Drivers/STM32F4xx_HAL_Driver/Src/stm32f4xx_hal_dma_ex.c \
Drivers/STM32F4xx_HAL_Driver/Src/stm32f4xx_hal_dma.c \
Drivers/STM32F4xx_HAL_Driver/Src/stm32f4xx_hal_pwr.c \
Drivers/STM32F4xx_HAL_Driver/Src/stm32f4xx_hal_pwr_ex.c \
Drivers/STM32F4xx_HAL_Driver/Src/stm32f4xx_hal_cortex.c \
Drivers/STM32F4xx_HAL_Driver/Src/stm32f4xx_hal.c \
Drivers/STM32F4xx_HAL_Driver/Src/stm32f4xx_hal_exti.c \
Drivers/STM32F4xx_HAL_Driver/Src/stm32f4xx_hal_uart.c \
uC-OS3/uC-OS3/Ports/ARM-Cortex-M/ARMv7-M/os_cpu_c.c \
uC-OS3/uC-OS3/Source/os_cfg_app.c \
uC-OS3/uC-OS3/Source/os_core.c \
uC-OS3/uC-OS3/Source/os_dbg.c \
uC-OS3/uC-OS3/Source/os_flag.c \
uC-OS3/uC-OS3/Source/os_mem.c \
uC-OS3/uC-OS3/Source/os_msg.c \
uC-OS3/uC-OS3/Source/os_mutex.c \
uC-OS3/uC-OS3/Source/os_prio.c \
uC-OS3/uC-OS3/Source/os_q.c \
uC-OS3/uC-OS3/Source/os_sem.c \
uC-OS3/uC-OS3/Source/os_stat.c \
uC-OS3/uC-OS3/Source/os_task.c \
uC-OS3/uC-OS3/Source/os_tick.c \
uC-OS3/uC-OS3/Source/os_time.c \
uC-OS3/uC-OS3/Source/os_tmr.c \
uC-OS3/uC-OS3/Source/os_var.c \
uC-LIB/lib_ascii.c \
uC-LIB/lib_math.c \
uC-LIB/lib_mem.c \
uC-LIB/lib_str.c \
uC-CPU/cpu_core.c \
uC-CPU/ARM-Cortex-M/ARMv7-M/cpu_c.c \
Core/Src/system_stm32f4xx.c

ASM_SOURCES = \
Algorithm/startup_stm32f401xe.s \
uC-OS3/uC-OS3/Ports/ARM-Cortex-M/ARMv7-M/GNU/os_cpu_a.s \
uC-CPU/ARM-Cortex-M/ARMv7-M/GNU/cpu_a.s

#######################################
# Binaries
#######################################
PREFIX = arm-none-eabi-
CC = $(PREFIX)gcc
AS = $(PREFIX)gcc -x assembler-with-cpp
CP = $(PREFIX)objcopy
SZ = $(PREFIX)size

#######################################
# CFLAGS
#######################################
CPU = -mcpu=cortex-m4
FPU = -mfpu=fpv4-sp-d16
FLOAT-ABI = -mfloat-abi=soft
MCU = $(CPU) -mthumb $(FPU) $(FLOAT-ABI)

C_DEFS = -DUSE_HAL_DRIVER \
-DUSE_HAL_DRIVER \
-DSTM32F401xE

C_INCLUDES =  \
-I. \
-ICore/Inc \
-IAlgorithm \
-ISensors \
-IuC-OS3/uC-OS3/Source \
-IuC-OS3/uC-OS3/Ports/ARM-Cortex-M/ARMv7-M/GNU \
-IDrivers/STM32F4xx_HAL_Driver/Inc \
-IuC-LIB \
-IuC-LIB/Ports \
-IuC-CPU/ARM-Cortex-M/ARMv7-M/GNU \
-IuC-CPU/ARM-Cortex-M/ARMv7-M \
-IuC-CPU \
-IDrivers/CMSIS/Device/ST/STM32F4xx/Include \
-IDrivers/CMSIS/Include \
-IDrivers/STM32F4xx_HAL_Driver/Inc/Legacy  \
-IDrivers/STM32F4xx_HAL_Driver/Inc/Legacy

CFLAGS = $(MCU) $(C_DEFS) $(C_INCLUDES) $(OPT) -Wall -fdata-sections -ffunction-sections 

ifeq ($(DEBUG), 1)
CFLAGS += -g -gdwarf-2
endif

CFLAGS += -MMD -MP -MF"$(@:%.o=%.d)"

LDFLAGS = $(MCU) -specs=nano.specs -u _printf_float -TSTM32F401XX_FLASH.ld -lc -lm -lnosys -Wl,-Map=$(BUILD_DIR)/$(TARGET).map,--cref -Wl,--gc-sections

#######################################
# Build Rules
#######################################
all: $(BUILD_DIR)/$(TARGET).elf $(BUILD_DIR)/$(TARGET).hex $(BUILD_DIR)/$(TARGET).bin

OBJECTS = $(addprefix $(BUILD_DIR)/,$(notdir $(C_SOURCES:.c=.o)))
vpath %.c $(sort $(dir $(C_SOURCES)))
OBJECTS += $(addprefix $(BUILD_DIR)/,$(notdir $(ASM_SOURCES:.s=.o)))
vpath %.s $(sort $(dir $(ASM_SOURCES)))

$(BUILD_DIR)/%.o: %.c Makefile | $(BUILD_DIR)
	$(CC) -c $(CFLAGS) $< -o $@

$(BUILD_DIR)/%.o: %.s Makefile | $(BUILD_DIR)
	$(AS) -c $(CFLAGS) $< -o $@

$(BUILD_DIR)/$(TARGET).elf: $(OBJECTS) Makefile
	$(CC) $(OBJECTS) $(LDFLAGS) -o $@
	$(SZ) $@

$(BUILD_DIR)/%.hex: $(BUILD_DIR)/%.elf | $(BUILD_DIR)
	$(CP) -O ihex $< $@

$(BUILD_DIR)/%.bin: $(BUILD_DIR)/%.elf | $(BUILD_DIR)
	$(CP) -O binary -S $< $@

$(BUILD_DIR):
	mkdir $@

clean:
	-rm -fR $(BUILD_DIR)

#######################################
# flash target (WSL / Windows)
#######################################
flash: all
	STM32_Programmer_CLI.exe -c port=SWD -w $(BUILD_DIR)/$(TARGET).elf -v -rst

flash_openocd: all
	openocd.exe -f interface/stlink.cfg -f target/stm32f4x.cfg -c "program $(BUILD_DIR)/$(TARGET).elf verify reset exit"

-include $(wildcard $(BUILD_DIR)/*.d)
