# 🚁 TOINAYM Quadcopter System Architecture

## Project Overview
**TOINAYM** is an STM32F401-based quadcopter firmware system with advanced sensor fusion (Madgwick/Mahony AHRS), PID control, and data logging to flash memory.

---

## 1. System Layers

```
┌─────────────────────────────────────────────────────┐
│           APPLICATION LAYER                         │
│  ┌──────────────┐  ┌──────────────┐  ┌──────────────┐
│  │ PID Control  │  │   AHRS Fusion │  │  Calibration │
│  │  Algorithm   │  │  (Madgwick)   │  │   Tuning     │
│  └──────────────┘  └──────────────┘  └──────────────┘
├─────────────────────────────────────────────────────┤
│              DRIVER & MIDDLEWARE LAYER              │
│  ┌──────────────┐  ┌──────────────┐  ┌──────────────┐
│  │  PWM Output  │  │   I2C Bus    │  │   USART/Tx   │
│  │  RC Input    │  │  Sensor I/F  │  │  Data Stream │
│  └──────────────┘  └──────────────┘  └──────────────┘
├─────────────────────────────────────────────────────┤
│          HARDWARE LAYER (STM32F401XE)               │
│  ┌──────────────┐  ┌──────────────┐  ┌──────────────┐
│  │ GPIO/Timers  │  │ I2C1/I2C3    │  │ USART1/USART2│
│  │ TIM2,3,4,5   │  │ Speed: 400K  │  │  115200 bps  │
│  └──────────────┘  └──────────────┘  └──────────────┘
└─────────────────────────────────────────────────────┘
```

---

## 2. Core Modules

### **2.1 Sensor Interface Module** (`Sensors/`)

| Sensor | Driver | Protocol | Purpose |
|--------|--------|----------|---------|
| **MPU6050** | `MPU6050.c/h` | I2C | 6-axis IMU (Accel + Gyro) |
| **QMC5883** | `QMC5883.c/h` | I2C | 3-axis Magnetometer (Compass) |
| **BMP180** | `bmp180.c/h` | I2C | Barometric sensor (Altitude) |

**I2C Bus Architecture:**
- Primary: I2C1 (MPU6050 + QMC5883)
- Secondary: I2C3 (BMP180)
- Clock: 400 kHz (Fast mode)

### **2.2 Algorithm Module** (`Algorithm/`)

#### **AHRS (Attitude & Heading Reference System)**
- **Madgwick.c/h** - Faster convergence, lower computational cost
- **Mahony.c/h** - Better long-term stability

**Algorithm Selection:**
```c
// From app_main.c
// Fuses accelerometer, gyroscope, and magnetometer data
// Output: Roll, Pitch, Yaw angles (Euler angles)
Angle angle = {.roll=0, .pitch=0, .yaw=0};
```

#### **PID Control** (`PID.c/h`)
Three independent PID loops:
1. **Roll PID** - Lateral stabilization
2. **Pitch PID** - Longitudinal stabilization  
3. **Yaw PID** - Rotation control

#### **Calibration** (`Calibration.c/h`)
- Accelerometer offset calibration
- Gyroscope drift compensation
- Magnetometer hard-iron calibration

#### **Flash Memory Management** (`Flash_EEPROM.c/h`)
- Persistent storage for calibration parameters
- PID tuning constants
- Configuration backup

### **2.3 Hardware Abstraction Layer** (`Core/Src/`)

| Module | Function | Peripheral |
|--------|----------|-------------|
| `tim.c` | PWM output to ESCs (Electronic Speed Controller) | TIM2, TIM3, TIM4, TIM5 |
| `i2c.c` | Inter-Integrated Circuit communication | I2C1, I2C3 |
| `usart.c` | Serial communication (debug/telemetry) | USART1, USART2 |
| `gpio.c` | General I/O control | GPIO ports |
| `PWM.c` | Motor PWM signal generation | Timer PWM channels |
| `RC_PWM.c` | Radio Control input capture | Input capture timers |

### **2.4 Communication Layer** (`Core/Src/Serial.c`)

**Two Communication Modes:**
1. **ANO Protocol** - Binary telemetry for ANO software
   - `#define USE_ANO_PROTOCOL 1`
2. **JSON Protocol** - Text data for Web Dashboard
   - `#define USE_ANO_PROTOCOL 0`
   - Output: `web_dashboard.html`

---

## 3. Data Flow Diagram

```
┌──────────────────────────────────────────────────────────────┐
│                    SENSOR DATA ACQUISITION (1ms)             │
├──────────────────────────────────────────────────────────────┤
│
│  MPU6050 (I2C1)     QMC5883 (I2C1)     BMP180 (I2C3)
│     │                   │                   │
│     └───Acel[3]────────┘───Mag[3]────────┘───Pressure/Temp
│         Gyro[3]
│         │
├──────────────────────────────────────────────────────────────┤
│                      DATA FILTERING (LPF)                     │
├──────────────────────────────────────────────────────────────┤
│  accFiltered[3]  ←  LPF(acc[3])     [Alpha = 0.4f]
│  gyroFiltered[3] ←  LPF(gyro[3])
│
├──────────────────────────────────────────────────────────────┤
│                   AHRS SENSOR FUSION (5ms)                    │
├──────────────────────────────────────────────────────────────┤
│  Madgwick_Update() or Mahony_Update()
│         │
│         └──→ Roll, Pitch, Yaw (Euler angles)
│
├──────────────────────────────────────────────────────────────┤
│                    PID CONTROL LOOP (10ms)                    │
├──────────────────────────────────────────────────────────────┤
│  Error = Target_Angle - Current_Angle
│  
│  PID_Roll  : Error_Roll   → PWM_M1, PWM_M3 (Front motors)
│  PID_Pitch : Error_Pitch  → PWM_M1, PWM_M2 (Front motors)
│  PID_Yaw   : Error_Yaw    → PWM_M1-M4 differential
│
├──────────────────────────────────────────────────────────────┤
│                   ESC/MOTOR CONTROL (PWM)                     │
├──────────────────────────────────────────────────────────────┤
│  TIM2: Motor 1 (Front-Right)    - CH1
│  TIM3: Motor 2 (Front-Left)     - CH1
│  TIM4: Motor 3 (Rear-Left)      - CH1
│  TIM5: Motor 4 (Rear-Right)     - CH1
│  Frequency: 1 kHz (1000 μs period)
│  Pulse: 1000-2000 μs (throttle control)
│
├──────────────────────────────────────────────────────────────┤
│              REMOTE CONTROL INPUT (RC PWM)                    │
├──────────────────────────────────────────────────────────────┤
│  RC_PWM.c: Input capture mode
│  Channels: Roll, Pitch, Yaw, Throttle (4 channels)
│  Frequency: 50 Hz (20ms period)
│
├──────────────────────────────────────────────────────────────┤
│           DATA LOGGING & TELEMETRY (50-100ms)                │
├──────────────────────────────────────────────────────────────┤
│  Serial output (ANO or JSON)
│  Flash storage (calibration data, logs)
│
└──────────────────────────────────────────────────────────────┘
```

---

## 4. Real-Time Task Scheduling

**FreeRTOS/uC-OS3 Tasks** (Based on `uC-OS3/` folder):

| Task | Period | Priority | Function |
|------|--------|----------|----------|
| **Task_Sensor** | 1 ms | HIGH | Read IMU/Compass/Barometer data |
| **Task_AHRS** | 5 ms | HIGH | Sensor fusion (Madgwick) |
| **Task_PID** | 10 ms | MEDIUM | PID control calculation |
| **Task_RC_Input** | 20 ms | MEDIUM | Read RC receiver PWM |
| **Task_Motor_Drive** | 1 ms | CRITICAL | Send PWM to ESCs |
| **Task_Com** | 50-100 ms | LOW | Serial/telemetry output |
| **Task_Flash** | 100 ms | LOW | Data logging to flash |

```
Timeline (milliseconds):
0ms   ┌─ Task_Sensor (Read sensors)
      ├─ Task_Motor_Drive (Update ESC PWM)
1ms   │
2ms   │
3ms   │
4ms   │
5ms   ├─ Task_AHRS (Sensor fusion)
      ├─ Task_Motor_Drive
6ms   │
7ms   │
8ms   │
9ms   │
10ms  ├─ Task_PID (Calculate control output)
      ├─ Task_Motor_Drive
      ├─ Task_RC_Input (Sample RC every 20ms)
      │
20ms  ├─ Task_RC_Input
      ├─ Task_Com (Send telemetry)
50ms  ├─ Task_Com (Send telemetry)
100ms ├─ Task_Flash (Log to EEPROM)
```

---

## 5. Signal Flow: From Input to Motor Control

```
RC Transmitter (2.4GHz)
      │
      ├─ Roll Input (Channel 1)
      ├─ Pitch Input (Channel 2)
      ├─ Throttle Input (Channel 3)
      └─ Yaw Input (Channel 4)
            │
            ▼
    RC Receiver Module
    (PWM output 1000-2000 μs)
            │
            ▼
    RC_PWM.c: Input Capture
    (Decode pulse width)
            │
    ┌───────┴───────┬────────────┬─────────────┐
    │               │            │             │
    ▼               ▼            ▼             ▼
 Roll_Cmd      Pitch_Cmd    Throttle_Cmd   Yaw_Cmd
    │               │            │             │
    └───────────────┴────────────┴─────────────┘
                    │
                    ▼
            app_main.c: Main Loop
            Set target angles
                    │
    ┌───────────────┴────────────────────┐
    │                                    │
    ▼                                    ▼
MPU6050 Reads               Sensor Fusion (AHRS)
Accel, Gyro           Estimate: Roll, Pitch, Yaw
    │                        │
    │                        ▼
    │                   PID Control
    │                   Calculate error:
    │                   - Roll Error
    │                   - Pitch Error
    │                   - Yaw Error
    │                        │
    │                        ▼
    │                   Motor Mixing Algorithm
    │                   M1 = Throttle + Roll + Pitch + Yaw
    │                   M2 = Throttle - Roll + Pitch - Yaw
    │                   M3 = Throttle + Roll - Pitch - Yaw
    │                   M4 = Throttle - Roll - Pitch + Yaw
    │                        │
    │                        ▼
    └──────────────► PWM Output (TIM2-5)
                     ESC → Motor Control
                     │
                     ▼
                   Motors Spin
                   (Stabilized Flight)
```

---

## 6. Memory Map

**Flash Memory (STM32F401: 256 KB)**
```
0x0800_0000 ┌─────────────────────────┐
            │  Bootloader/Vector Tbl  │ ~4 KB
0x0800_1000 ├─────────────────────────┤
            │  Main Application Code  │ ~240 KB
0x803F_0000 ├─────────────────────────┤
            │  Configuration/Calib.   │ ~16 KB
            │  (Flash_EEPROM sector)  │
0x0804_0000 └─────────────────────────┘
```

**RAM (STM32F401: 64 KB)**
```
0x2000_0000 ┌─────────────────────────┐
            │  Sensor Raw Data        │ ~100 bytes
0x2000_0100 ├─────────────────────────┤
            │  Filtered Data          │ ~100 bytes
0x2000_0200 ├─────────────────────────┤
            │  AHRS/Angle Data        │ ~50 bytes
0x2000_0300 ├─────────────────────────┤
            │  PID Control States     │ ~200 bytes
0x2000_0500 ├─────────────────────────┤
            │  RTOS/Task Stacks       │ ~30 KB
0x2000_8000 ├─────────────────────────┤
            │  Heap (Dynamic alloc)   │ ~20 KB
0x2001_0000 └─────────────────────────┘
```

---

## 7. Key Configuration Parameters

### **Sensor Configuration**
```c
// Low-Pass Filter coefficient (0.0 - 1.0)
float LPF_ALPHA = 0.4f;  // Balance between smoothing & responsiveness

// Magnetometer calibration (hard-iron offsets)
qmc.x_offset = ???  // Stored in Flash_EEPROM
qmc.y_offset = ???
qmc.z_offset = ???

// Accelerometer/Gyroscope calibration
// Stored in Flash_EEPROM after calibration routine
```

### **AHRS Configuration**
```c
// AHRS algorithm selection in app_main.c
#define USE_MADGWICK 1  // Faster, lower CPU
#define USE_MAHONY   0  // More stable

// AHRS sample rate (must match sensor ISR rate)
const float AHRS_SAMPLE_RATE = 100.0f;  // Hz
```

### **PID Tuning (Stored in Flash)**
```c
typedef struct {
    float Kp;  // Proportional gain
    float Ki;  // Integral gain
    float Kd;  // Derivative gain
} PID_Gains_t;

PID_Gains_t PID_Roll, PID_Pitch, PID_Yaw;
// Default values loaded from Flash_EEPROM
```

### **PWM Configuration**
```c
#define PWM_FREQUENCY   1000    // Hz (1 kHz)
#define PWM_MIN_PULSE   1000    // μs (Motor off)
#define PWM_MAX_PULSE   2000    // μs (Motor full throttle)
```

---

## 8. External Interfaces

### **I2C Slave Addresses**
| Device | Address | Protocol |
|--------|---------|----------|
| MPU6050 | 0x68 or 0x69 | I2C (Standard/Fast) |
| QMC5883 | 0x0D | I2C (Standard/Fast) |
| BMP180 | 0x77 | I2C (Standard/Fast) |

### **UART Interface**
| Port | Baud | Purpose |
|------|------|---------|
| USART1 | 115200 | Debug/Telemetry (ANO/JSON) |
| USART2 | Configurable | Optional secondary serial |

### **RC Receiver Input**
- PPM/PWM input on GPIO pins
- Input capture mode (rising/falling edge detection)
- 4 channels: Roll, Pitch, Throttle, Yaw

---

## 9. Development & Debugging

### **Flash & Debug Interface**
```bash
# STLink debugger connected via JTAG/SWD
# IDE: STM32CubeIDE or VSCode + Cortex Debug

make clean
make flash     # Program to STM32F401
make debug     # Start GDB debugging
```

### **Telemetry Monitoring**
```bash
# Option 1: ANO Protocol (Binary)
# Use ANO software for real-time monitoring

# Option 2: Web Dashboard
# Open: conmeo/toinaym/Algorithm/web_dashboard.html
# Requires JSON output mode (USE_ANO_PROTOCOL = 0)
```

### **Calibration Procedure**
1. Place quadcopter on level surface
2. Run accelerometer calibration routine
3. Rotate 360° in all axes for magnetometer calibration
4. System stores calibration data in Flash

---

## 10. System Dependencies

| Layer | Component | Version | License |
|-------|-----------|---------|---------|
| **HAL** | STM32F4xx_HAL_Driver | Latest | BSD-3 |
| **RTOS** | uC-OS3 | - | Proprietary |
| **CPU** | uC-CPU (ARM Cortex-M) | - | Proprietary |
| **Library** | uC-LIB (memory, math) | - | Proprietary |
| **Sensors** | Driver libs | Custom | Custom |

---

## 11. Control Flow Pseudocode

```c
// Main Loop (app_main.c - 1ms cycle)
while(1) {
    // 1. Sensor acquisition
    MPU6050_ReadAll(&Acel, &Gyro);
    QMC5883_ReadAll(&Mag);
    BMP180_ReadAll(&Pressure, &Temperature);
    
    // 2. Data filtering (Low-Pass Filter)
    accFiltered = LPF(accFiltered, Acel, LPF_ALPHA);
    gyroFiltered = LPF(gyroFiltered, Gyro, LPF_ALPHA);
    
    // 3. AHRS update (every 5ms)
    if (ahrs_timer >= 5ms) {
        Madgwick_Update(accFiltered, gyroFiltered, mag);
        angle = Get_Euler_Angles();
    }
    
    // 4. PID control (every 10ms)
    if (pid_timer >= 10ms) {
        error_roll = rc_roll_cmd - angle.roll;
        error_pitch = rc_pitch_cmd - angle.pitch;
        error_yaw = rc_yaw_cmd - angle.yaw;
        
        pid_out_roll = PID_Calculate(&PID_Roll, error_roll);
        pid_out_pitch = PID_Calculate(&PID_Pitch, error_pitch);
        pid_out_yaw = PID_Calculate(&PID_Yaw, error_yaw);
    }
    
    // 5. Motor mixing
    PWM_M1 = rc_throttle + pid_out_roll + pid_out_pitch + pid_out_yaw;
    PWM_M2 = rc_throttle - pid_out_roll + pid_out_pitch - pid_out_yaw;
    PWM_M3 = rc_throttle + pid_out_roll - pid_out_pitch - pid_out_yaw;
    PWM_M4 = rc_throttle - pid_out_roll - pid_out_pitch + pid_out_yaw;
    
    // 6. Update PWM (ESC motor commands)
    TIM_SetPWM(TIM2, PWM_M1);
    TIM_SetPWM(TIM3, PWM_M2);
    TIM_SetPWM(TIM4, PWM_M3);
    TIM_SetPWM(TIM5, PWM_M4);
    
    // 7. Telemetry output (every 50ms)
    if (com_timer >= 50ms) {
        Serial_SendTelemetry(angle, accFiltered, gyroFiltered);
    }
}
```

---

## 12. System Performance Metrics

| Metric | Value | Notes |
|--------|-------|-------|
| **Sensor Polling** | 1 kHz (1 ms) | Real-time IMU/Compass/Baro |
| **AHRS Update Rate** | 200 Hz (5 ms) | Madgwick/Mahony fusion |
| **PID Control Rate** | 100 Hz (10 ms) | Standard for quadrotor |
| **PWM Output Freq** | 1 kHz (1 ms) | ESC update rate |
| **RC Input Sample** | 50 Hz (20 ms) | Standard RC protocol |
| **Telemetry Rate** | 10-20 Hz (50-100 ms) | Depends on protocol |
| **CPU Clock** | 84 MHz | STM32F401 @84MHz |
| **Latency (Sensor→Motor)** | ~15-20 ms | AHRS + PID + PWM |

---

## 13. Troubleshooting Guide

| Issue | Likely Cause | Solution |
|-------|-------------|----------|
| Motors don't respond | RC PPM not detected | Check RC_PWM.c input capture |
| Oscillations/Wobbling | PID Kd too high | Reduce Kd, check LPF_ALPHA |
| Drift in angles | Gyro bias not calibrated | Run calibration routine |
| Sensor not detected | I2C address mismatch | Verify MPU6050/QMC5883 I2C addr |
| Uneven motor speed | Mixing algorithm error | Check motor_mixing() function |
| Crashes/Resets | Stack overflow | Reduce RTOS task stack sizes |

---

**Last Updated:** 2026-05-05  
**Project:** TOINAYM Quadcopter Control System  
**Platform:** STM32F401XE Microcontroller
