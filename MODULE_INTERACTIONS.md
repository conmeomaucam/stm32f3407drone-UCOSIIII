# 🚁 TOINAYM Module Interaction & Integration Guide

## 1. Module Dependency Graph

```
┌──────────────────────────────────────────────────────────────┐
│                    APPLICATION LAYER                          │
├──────────────────────────────────────────────────────────────┤
│                                                               │
│  ┌─────────────────┐      ┌─────────────────┐                │
│  │   app_main.c    │      │   Makefile      │                │
│  │  (Main loop &   │      │ (Build system)  │                │
│  │   task mgmt)    │      └─────────────────┘                │
│  └────────┬────────┘                                         │
│           │                                                   │
│  ┌────────┴────────┬──────────────┬────────────┐             │
│  │                 │              │            │             │
│  ▼                 ▼              ▼            ▼             │
│ ┌──────────┐  ┌──────────┐  ┌──────────┐ ┌──────────┐       │
│ │Algorithm │  │Calibration  │Flash     │ │Sensors   │       │
│ │Modules   │  │Tuning       │EEPROM    │ │Interface │       │
│ ├──────────┤  ├──────────┤  ├──────────┤ ├──────────┤       │
│ │• PID.c   │  │• Calib.c │  │• Flash   │ │• MPU6050 │       │
│ │• AHRS    │  │  .h      │  │  _EEPROM.│ │• QMC5883 │       │
│ │  Madgwick│  │          │  │  c/h     │ │• BMP180  │       │
│ │  Mahony  │  │          │  │          │ │          │       │
│ └──────────┘  └──────────┘  └──────────┘ └──────────┘       │
│                                                               │
└──────────────────────────────────────────────────────────────┘
                              │
┌──────────────────────────────────────────────────────────────┐
│                  DRIVER ABSTRACTION LAYER                     │
├──────────────────────────────────────────────────────────────┤
│                                                               │
│  ┌────────────────┐  ┌────────────────┐  ┌────────────────┐ │
│  │  PWM Motor     │  │  RC PWM Input  │  │  Serial/UART   │ │
│  │  Drivers       │  │  Decoder       │  │  (Telemetry)   │ │
│  ├────────────────┤  ├────────────────┤  ├────────────────┤ │
│  │• PWM.c         │  │• RC_PWM.c      │  │• Serial.c      │ │
│  │• tim.c         │  │• Input capture │  │• USART.c       │ │
│  │• TIM2-5        │  │• Timer ISR     │  │• 115200 bps    │ │
│  │  (1kHz)        │  │  (20ms)        │  │                │ │
│  └────────────────┘  └────────────────┘  └────────────────┘ │
│                                                               │
└──────────────────────────────────────────────────────────────┘
                              │
┌──────────────────────────────────────────────────────────────┐
│                   COMMUNICATION LAYER                         │
├──────────────────────────────────────────────────────────────┤
│                                                               │
│  ┌────────────────────────┐  ┌────────────────────────┐      │
│  │ I2C Bus (400 kHz)      │  │ GPIO & Interrupts      │      │
│  ├────────────────────────┤  ├────────────────────────┤      │
│  │ I2C1:                  │  │ • EXTI for sensors     │      │
│  │ ├─ MPU6050 (0x68)      │  │ • Timer interrupts     │      │
│  │ ├─ QMC5883 (0x0D)      │  │ • Priority-based       │      │
│  │                        │  │                        │      │
│  │ I2C3:                  │  │                        │      │
│  │ ├─ BMP180 (0x77)       │  │                        │      │
│  └────────────────────────┘  └────────────────────────┘      │
│                                                               │
└──────────────────────────────────────────────────────────────┘
                              │
┌──────────────────────────────────────────────────────────────┐
│                     HARDWARE LAYER                            │
├──────────────────────────────────────────────────────────────┤
│                                                               │
│  ┌─────────────────────────────────────────────────────┐    │
│  │  STM32F401XE Microcontroller                        │    │
│  │  ├─ CPU: ARM Cortex-M4 @ 84 MHz                    │    │
│  │  ├─ RAM: 64 KB SRAM                                │    │
│  │  ├─ Flash: 256 KB (ROM)                            │    │
│  │  ├─ Peripherals:                                   │    │
│  │  │  ├─ I2C1, I2C3 (400 kHz fast mode)              │    │
│  │  │  ├─ TIM2, TIM3, TIM4, TIM5 (PWM output)         │    │
│  │  │  ├─ USART1, USART2 (serial)                     │    │
│  │  │  ├─ GPIO (general I/O)                          │    │
│  │  │  ├─ EXTI (external interrupts)                  │    │
│  │  │  ├─ ADC (analog conversion)                     │    │
│  │  │  └─ SysTick (system timer)                      │    │
│  │  └─ Package: LQFP100 (100-pin)                     │    │
│  └─────────────────────────────────────────────────────┘    │
│                                                               │
└──────────────────────────────────────────────────────────────┘
```

---

## 2. Detailed Module Interactions

### 2.1 Sensor Module Interactions

```
┌────────────────────────────────────────────────────────┐
│           Sensor Module (Sensors/)                     │
└────────────────────────────────────────────────────────┘
         │                    │                    │
         │                    │                    │
    MPU6050.c            QMC5883.c             BMP180.c
    (6-axis IMU)         (3-axis Compass)      (Barometer)
         │                    │                    │
         │                    │                    │
    I2C1 @ 0x68         I2C1 @ 0x0D          I2C3 @ 0x77
         │                    │                    │
         └────────┬───────────┴────────────────┘
                  │
                  ▼
    ┌──────────────────────────────────┐
    │ i2c.c (I2C Driver)               │
    │ ├─ HAL_I2C_Master_Transmit()     │
    │ ├─ HAL_I2C_Master_Receive()      │
    │ └─ I2C1/I2C3 init & config       │
    └──────────────────────────────────┘
         │
         ▼ (1ms cycle interrupt)
    ┌──────────────────────────────────┐
    │ app_main.c: Task_Sensor()        │
    │ Read all 3 sensors in sequence   │
    └──────────────────────────────────┘
         │
         ├─ Raw: Acel[3], Gyro[3]
         ├─ Converted: acc[3], gyro[3]
         ├─ Unit scale factors applied
         │
         ▼
    ┌──────────────────────────────────┐
    │ Low-Pass Filter (LPF)            │
    │ accFiltered = (1-α)*prev + α*new │
    │ gyroFiltered = (1-α)*prev + α*new│
    │ α = LPF_ALPHA = 0.4f             │
    └──────────────────────────────────┘
         │
         ├─ accFiltered[3]  ─┐
         ├─ gyroFiltered[3] ─┤
         └─ mag[3] ──────────┼─► Sensor Fusion Pipeline
                             │
                             ▼
                    ┌──────────────────────┐
                    │ AHRS Algorithm       │
                    │ (Madgwick/Mahony)    │
                    └──────────────────────┘
```

### 2.2 Algorithm Module Interactions

```
┌────────────────────────────────────────────────────────┐
│        Algorithm Module (Algorithm/)                   │
└────────────────────────────────────────────────────────┘
     │              │              │              │
     │              │              │              │
PID.c          MadgwickAHRS.c  MahonyAHRS.c  Calibration.c
(PID Control)  (Quaternion     (PI feedback) (Sensor tuning)
               fusion)            
     │              │              │              │
     └──────────────┴──────────────┴──────────────┘
                    │
                    ▼
        ┌───────────────────────────────┐
        │ Flash_EEPROM.c (Persistent)   │
        │ ├─ Store PID gains (Kp,Ki,Kd)│
        │ ├─ Store calibration offsets  │
        │ ├─ Store configuration flags  │
        │ └─ CRC validation             │
        └───────────────────────────────┘
                    │
                    ▼
        ┌───────────────────────────────┐
        │ System Parameters Structure   │
        │ {                             │
        │   PID_t PID_Roll              │
        │   PID_t PID_Pitch             │
        │   PID_t PID_Yaw               │
        │   float LPF_ALPHA             │
        │   Calibration_t calib         │
        │ }                             │
        └───────────────────────────────┘

Interaction Flow:
  On Boot:
    Flash_EEPROM → Load parameters → Algorithm initialize
  
  During Flight:
    Sensor data → Algorithm calculate → Update params → Motor output
  
  On Calibration Request:
    Calibration.c → Collect data → Store to Flash → Update params
```

### 2.3 Control Loop Interactions

```
Continuous 10ms PID Loop:

Time: 0ms
  ├─ Read current attitude from AHRS
  │  Angle.roll, Angle.pitch, Angle.yaw
  │
  ├─ Read RC command inputs
  │  rc_roll_cmd, rc_pitch_cmd, rc_yaw_cmd, rc_throttle
  │
  ├─ Calculate errors
  │  err_roll = rc_roll_cmd - Angle.roll
  │  err_pitch = rc_pitch_cmd - Angle.pitch
  │  err_yaw = rc_yaw_cmd - Angle.yaw
  │
  ├─ Execute 3 PID loops (parallel execution)
  │  │
  │  ├─ PID_Roll:
  │  │   output_roll = PID_Calculate(&PID_Roll, err_roll)
  │  │   └─ Uses: Kp, Ki, Kd (loaded from Flash)
  │  │
  │  ├─ PID_Pitch:
  │  │   output_pitch = PID_Calculate(&PID_Pitch, err_pitch)
  │  │
  │  └─ PID_Yaw:
  │      output_yaw = PID_Calculate(&PID_Yaw, err_yaw)
  │
  ├─ Apply motor mixing
  │  PWM_M1 = rc_throttle + output_roll + output_pitch + output_yaw
  │  PWM_M2 = rc_throttle - output_roll + output_pitch - output_yaw
  │  PWM_M3 = rc_throttle + output_roll - output_pitch - output_yaw
  │  PWM_M4 = rc_throttle - output_roll - output_pitch + output_yaw
  │
  ├─ Saturation check
  │  Constrain each PWM to [1000, 2000] μs
  │
  └─ Update motor drivers
     PWM.c:
       └─ Send PWM_M1-4 to TIM2, TIM3, TIM4, TIM5
          └─ ESC receives PWM signal
             └─ Motor speed controlled

Time: 1ms
  └─ Repeat sensor acquisition + LPF

Time: 5ms
  └─ AHRS fusion update (every 5ms)

Time: 10ms
  └─ PID loop repeats (as shown above)
```

### 2.4 I2C Communication Protocol

```
Multi-Master I2C Bus Coordination:

STM32F401 (Master) communicates with 3 Slave Sensors:

┌─────────────────────────────────────────────────────────┐
│ I2C1 (400 kHz, SDA: PB7, SCL: PB6)                     │
│                                                         │
│ Device 1: MPU6050 (0x68)                               │
│   Read 6 bytes: Accel X/Y/Z (registers 0x3B-0x40)     │
│   Read 6 bytes: Gyro X/Y/Z (registers 0x43-0x48)      │
│   Total time: ~500 μs                                  │
│                                                         │
│ Device 2: QMC5883 (0x0D)                               │
│   Read 6 bytes: Mag X/Y/Z (registers 0x00-0x05)       │
│   Total time: ~500 μs                                  │
│                                                         │
│ Arbitration: Sequential polling (master controlled)    │
└─────────────────────────────────────────────────────────┘

┌─────────────────────────────────────────────────────────┐
│ I2C3 (400 kHz, SDA: PC9, SCL: PA8)                     │
│                                                         │
│ Device 3: BMP180 (0x77)                                │
│   Read Pressure & Temperature (multi-byte read)        │
│   Total time: ~500 μs                                  │
│                                                         │
│ Note: I2C3 isolated to reduce bus contention           │
└─────────────────────────────────────────────────────────┘

I2C Read Sequence (MPU6050 example):

1. Master sends START
2. Master sends device address (0x68) + Write bit (0)
3. Slave acknowledges
4. Master sends register address (0x3B)
5. Slave acknowledges
6. Master sends RESTART (repeated START)
7. Master sends device address (0x68) + Read bit (1)
8. Slave acknowledges
9. Slave sends 6 bytes of data (Accel X_H, X_L, Y_H, Y_L, Z_H, Z_L)
10. Master acknowledges each byte except last
11. Master sends NACK on last byte
12. Master sends STOP

Timing:
- 9 bits per byte (8 data + 1 ack)
- 400 kHz clock = 2.5 μs per bit
- Per byte: ~25 μs
- 6 bytes: ~150 μs
- Plus START, address, register selection: +~100 μs
- Total: ~250 μs per sensor
```

### 2.5 Interrupt Priority Handling

```
STM32F401 Interrupt Levels:

Priority 0 (HIGHEST - Critical)
  ├─ SysTick (System timer) ──┐
  │ └─ RTOS task scheduler      ├─ Time-critical
  │                             │
  └─ TIM2-5 PWM output ISR ─────┘
     (Motor command update - cannot miss)

Priority 1 (HIGH)
  ├─ I2C1 event interrupt
  │  └─ Sensor data transfer (MPU6050, QMC5883)
  │
  ├─ I2C3 event interrupt
  │  └─ Barometer data transfer (BMP180)
  │
  └─ EXTI (MPU6050 INT pin)
     └─ IMU interrupt on new data ready

Priority 2 (MEDIUM)
  ├─ TIM_CC (Input capture)
  │  └─ RC PWM input decoder
  │
  └─ USART1 RX/TX
     └─ Telemetry serial port

Priority 3 (LOW)
  └─ General purpose timer
     └─ Optional: Data logging timer

Rule:
  Lower priority tasks (Task_Com, Task_Flash) can be preempted
  Higher priority tasks complete before resuming lower tasks
```

---

## 3. Data Flow Through Complete System

```
START → Boot (main.c) → Initialize Hardware (stm32f4xx_hal_msp.c)
                        ├─ Clock config
                        ├─ I2C init (I2C1, I2C3)
                        ├─ Timer init (TIM2-5)
                        ├─ USART init
                        └─ GPIO setup
                        
                        ↓
                        
Application Initialization (app_main.c: System_Init)
├─ Sensor discovery (verify all I2C devices present)
├─ Load calibration from Flash
├─ Initialize AHRS algorithm
├─ Initialize PID controllers
└─ Start RTOS kernel

                        ↓
                        
    ┌───────── MAIN LOOP (1ms tick) ─────────┐
    │                                        │
    │  Task_Sensor (100% CPU, ~0.5ms)       │
    │  └─ Read all sensors from I2C         │
    │     └─ Acel[], Gyro[], Mag[]          │
    │                                        │
    │  Task_Motor_Drive (Critical)          │
    │  └─ Update PWM output to ESCs         │
    │     └─ Motors spin at commanded speed │
    │                                        │
    │  Task_AHRS @ 5ms                      │
    │  └─ Sensor fusion (Madgwick/Mahony)   │
    │     └─ Calculate Roll, Pitch, Yaw     │
    │                                        │
    │  Task_PID @ 10ms                      │
    │  └─ PID calculations                  │
    │  └─ Motor mixing                      │
    │  └─ Update PWM values                 │
    │                                        │
    │  Task_RC_Input @ 20ms                 │
    │  └─ Decode RC receiver PPM/PWM        │
    │                                        │
    │  Task_Com @ 50ms                      │
    │  └─ Send telemetry (JSON or ANO)      │
    │                                        │
    │  Task_Flash @ 100ms                   │
    │  └─ Write to EEPROM (if needed)       │
    │                                        │
    └─────────────────────────────────────────┘
                        │
                        ↓ (Continuous loop)
                    
                    FLIGHT STABLE
                    
                        │
                        ↓ (Landing command from RC)
                    
Stop Motors → Calibration Data Flush → System Shutdown
```

---

## 4. Signal Handoff Between Modules

```
┌─────────────────────────────────────────────────────────────┐
│                    Sensor Reading Phase                      │
│                    (Every 1ms)                               │
└─────────────────────────────────────────────────────────────┘
    MPU6050 ──(I2C)──► i2c.c ──► MPU6050.c ──► SensorData_t
    QMC5883 ──(I2C)──► i2c.c ──► QMC5883.c ──► SensorData_t
    BMP180  ──(I2C)──► i2c.c ──► bmp180.c  ──► SensorData_t

    ▼ Hand-off: Raw sensor data stored in global variables
    
    Acel[], Gyro[], Mag[] ◄── SensorData_t
    
┌─────────────────────────────────────────────────────────────┐
│                 Data Filtering Phase                         │
│                 (Every 1ms)                                  │
└─────────────────────────────────────────────────────────────┘
    accFiltered ◄── LPF(Acel)
    gyroFiltered ◄── LPF(Gyro)
    
    ▼ Hand-off: Filtered signals ready for fusion
    
┌─────────────────────────────────────────────────────────────┐
│              AHRS Fusion Phase                               │
│              (Every 5ms)                                     │
└─────────────────────────────────────────────────────────────┘
    accFiltered, gyroFiltered, mag
    
    ├─► MadgwickAHRS.c ──► q0, q1, q2, q3 (quaternion)
    │                         │
    │                         └─► Convert to Euler angles
    │
    └─► MahonyAHRS.c ────► Roll, Pitch, Yaw
    
    ▼ Hand-off: Attitude angles to controller
    
    Angle struct {
        float roll;
        float pitch;
        float yaw;
    }
    
┌─────────────────────────────────────────────────────────────┐
│              RC Input Decoding Phase                         │
│              (Every 20ms)                                    │
└─────────────────────────────────────────────────────────────┘
    RC_PWM ──(Input Capture)──► RC_PWM.c ──► Channel decode
    
    ├─ Channel 1: rc_roll_cmd
    ├─ Channel 2: rc_pitch_cmd
    ├─ Channel 3: rc_throttle
    └─ Channel 4: rc_yaw_cmd
    
    ▼ Hand-off: Pilot commands to controller
    
┌─────────────────────────────────────────────────────────────┐
│              PID Control Phase                               │
│              (Every 10ms)                                    │
└─────────────────────────────────────────────────────────────┘
    Target (RC cmd) vs Current (AHRS angle)
    
    Error ──► PID.c ──► Output
    
    ├─ error_roll ──► PID_Roll ──► output_roll
    ├─ error_pitch ─► PID_Pitch ─► output_pitch
    └─ error_yaw ──► PID_Yaw ────► output_yaw
    
    ▼ Hand-off: Stabilization moments to motor mixer
    
┌─────────────────────────────────────────────────────────────┐
│              Motor Mixing Phase                              │
│              (Every 10ms)                                    │
└─────────────────────────────────────────────────────────────┘
    output_roll, output_pitch, output_yaw, throttle
    
    Motor Mixing Algorithm:
    ├─ PWM_M1 = throttle + roll + pitch + yaw
    ├─ PWM_M2 = throttle - roll + pitch - yaw
    ├─ PWM_M3 = throttle + roll - pitch - yaw
    └─ PWM_M4 = throttle - roll - pitch + yaw
    
    ▼ Hand-off: Motor commands to drivers
    
┌─────────────────────────────────────────────────────────────┐
│              PWM Output Phase                                │
│              (Every 1ms update)                              │
└─────────────────────────────────────────────────────────────┘
    PWM_M1-M4 ──► PWM.c / tim.c
    
    ├─ PWM_M1 ──► TIM2_CH1 ──► ESC_1 ──► Motor_1
    ├─ PWM_M2 ──► TIM3_CH1 ──► ESC_2 ──► Motor_2
    ├─ PWM_M3 ──► TIM4_CH1 ──► ESC_3 ──► Motor_3
    └─ PWM_M4 ──► TIM5_CH1 ──► ESC_4 ──► Motor_4
    
    Result: Motors adjust thrust to stabilize vehicle
    
    ▼ Feedback Loop ◄──── Back to Sensor Reading
    
    Motion detected by IMU → New angle measured
    → AHRS calculates new attitude
    → PID compares with command
    → Motors adjust
    → Smooth stabilized flight
```

---

## 5. Build & Compilation Dependencies

```
Makefile dependency chain:

STM32F401_FLASH.ld (Linker script)
         │
         ├─ main.c
         ├─ app_main.c
         ├─ stm32f4xx_hal_msp.c
         ├─ stm32f4xx_it.c (interrupt handlers)
         │
Core/Src/*.c (HAL implementation):
         ├─ gpio.c
         ├─ i2c.c
         ├─ tim.c
         ├─ usart.c
         ├─ system_stm32f4xx.c
         │
Algorithm/*.c (Control algorithms):
         ├─ PID.c
         ├─ MadgwickAHRS.c
         ├─ MahonyAHRS.c
         ├─ Calibration.c
         ├─ Flash_EEPROM.c
         │
Sensors/*.c (Sensor drivers):
         ├─ MPU6050.c
         ├─ QMC5883.c
         ├─ bmp180.c
         │
Drivers/STM32F4xx_HAL_Driver/Src/*.c (STM library)
         ├─ stm32f4xx_hal.c
         ├─ stm32f4xx_hal_gpio.c
         ├─ stm32f4xx_hal_i2c.c
         ├─ stm32f4xx_hal_tim.c
         ├─ stm32f4xx_hal_uart.c
         │
uC-OS3/ & uC-CPU/ & uC-LIB/ (RTOS framework)
         ├─ os_core.c
         ├─ os_task.c
         ├─ cpu_core.c
         ├─ lib_mem.c
         │
startup_stm32f401xe.s (Assembly startup)
         └─ Vector table

            ↓ (All compiled & linked)
            
        firmware.elf
            │
            ├─ firmware.hex (Intel HEX format)
            └─ firmware.bin (Raw binary)
                    │
                    ▼ (Flashed to STM32F401)
                    
            Program runs on device!
```

---

## 6. Runtime Memory Usage

```
Memory profiling snapshot (during flight):

┌─ FLASH (256 KB)
│  ├─ Vector table: 400 bytes
│  ├─ main.c code: ~15 KB
│  ├─ app_main.c code: ~20 KB
│  ├─ Algorithm modules: ~25 KB
│  ├─ Sensor drivers: ~10 KB
│  ├─ STM HAL driver: ~50 KB
│  ├─ RTOS kernel: ~40 KB
│  ├─ Startup/system: ~5 KB
│  └─ Available for data/params: ~36 KB
│     (Usually not used; used for EEPROM emulation)
│
└─ RAM (64 KB)
   ├─ Global sensor data: 100 bytes
   ├─ Filtered data: 100 bytes
   ├─ AHRS state: 100 bytes
   ├─ PID states (3 controllers): 200 bytes
   ├─ RC command data: 50 bytes
   ├─ Communication buffer: 512 bytes
   ├─ RTOS kernel: ~2 KB
   ├─ Task stacks (4 tasks): ~20 KB
   ├─ Heap (dynamic allocation): ~10 KB
   └─ Available free: ~30 KB
   
Status: ✓ Comfortable margin, no memory pressure
```

---

**Document Version:** 1.0  
**Last Updated:** 2026-05-05  
**Project:** TOINAYM Quadcopter System  
**Author:** System Analysis  
