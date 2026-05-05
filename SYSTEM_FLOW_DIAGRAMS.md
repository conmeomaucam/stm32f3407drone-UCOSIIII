# 🚁 TOINAYM System Flow Visualization

## Quick Reference Diagrams

### 1. Boot Sequence

```
Power ON
   │
   ▼
┌─────────────────────────────┐
│  main.c: main()             │
│  - HAL_Init()               │
│  - SystemClock_Config()     │
│  - MX_GPIO_Init()           │
│  - MX_I2C1_Init()           │
│  - MX_I2C3_Init()           │
│  - MX_USART1_UART_Init()    │
│  - MX_TIM2_Init() ... TIM5  │
│  - HAL_TIM_PWM_Start()      │
└─────────────────────────────┘
   │
   ▼
┌─────────────────────────────┐
│  app_main.c: System_Init()  │
│  - Sensor initialization    │
│  - AHRS algorithm setup     │
│  - PID controller init      │
│  - Load calibration data    │
│  - RTOS task creation       │
└─────────────────────────────┘
   │
   ▼
┌─────────────────────────────┐
│  app_main.c: Main Loop      │
│  - Infinite task scheduler  │
│  - Priority-based execution │
└─────────────────────────────┘
```

---

### 2. Sensor Data Pipeline

```
IMU Sensors (100 Hz interrupt)
┌─────────────────────────────────────────────────────┐
│ MPU6050 (I2C1) → INT pin → EXTI interrupt          │
│ - 3-axis Accelerometer                              │
│ - 3-axis Gyroscope                                  │
│ Read: acel[], gyro[]                                │
└─────────────────────────────────────────────────────┘
                    │
                    ▼
┌─────────────────────────────────────────────────────┐
│ Sensor Data Structure (SensorData_t)                │
│ {                                                    │
│   int16_t Acel[3];  // Raw acceleration            │
│   int16_t Gyro[3];  // Raw angular velocity        │
│   int16_t Mag[3];   // Raw magnetic field          │
│ }                                                    │
└─────────────────────────────────────────────────────┘
                    │
                    ▼
┌─────────────────────────────────────────────────────┐
│ Unit Conversion (LSB to physical units)             │
│ acc[0] = (float)Acel[0] / 2048.0f * 9.81 m/s²      │
│ gyro[0] = (float)Gyro[0] / 16.4f * 0.0175 rad/s    │
│ mag[0] = (float)Mag[0] / 2500.0f * 100 μT          │
└─────────────────────────────────────────────────────┘
                    │
                    ▼
┌─────────────────────────────────────────────────────┐
│ Low-Pass Filter (Butterworth @ LPF_ALPHA=0.4)       │
│ accFiltered[i] = (1-α)*accFiltered[i] + α*acc[i]    │
│ gyroFiltered[i] = (1-α)*gyroFiltered[i] + α*gyro[i] │
│ Result: Smoother signals, reduced noise             │
└─────────────────────────────────────────────────────┘
                    │
                    ▼
            ┌───────┴───────┐
            │               │
            ▼               ▼
    Complementary     Altitude
    Filter Input      Calculation
    (Roll/Pitch)      (BMP180)
```

---

### 3. AHRS Sensor Fusion Flow

```
Input: Filtered Accelerometer, Gyroscope, Magnetometer
           │
           ▼
┌─────────────────────────────────┐
│ Madgwick Algorithm (Choice A)   │ ← Faster, 6-DOF fusion
│ - Gyroscope integration         │   (Accel + Gyro only)
│ - Accelerometer correction      │
│ - Mag field constraint (optional)
│ β parameter = 0.1f (tunable)    │
│ Sample rate = 200 Hz            │
└─────────────────────────────────┘
              OR
┌─────────────────────────────────┐
│ Mahony Algorithm (Choice B)     │ ← More stable
│ - PI control feedback           │   (Accel + Gyro + Mag)
│ - Gyro bias correction          │
│ - Magnetometer integration      │
│ Kp = 0.5f, Ki = 0.0f (tunable)  │
│ Sample rate = 200 Hz            │
└─────────────────────────────────┘
           │
           ▼
┌─────────────────────────────────┐
│ Quaternion Output (q0,q1,q2,q3) │
│ Internal representation         │
│ for Euler angle conversion      │
└─────────────────────────────────┘
           │
           ▼
┌─────────────────────────────────┐
│ Euler Angles Conversion         │
│ Roll  = atan2(2(q0*q1+q2*q3),   │
│              1-2(q1²+q2²))      │
│ Pitch = asin(2(q0*q2-q3*q1))    │
│ Yaw   = atan2(2(q0*q3+q1*q2),   │
│              1-2(q2²+q3²))      │
│                                 │
│ Result: angle.roll              │
│         angle.pitch             │
│         angle.yaw               │
└─────────────────────────────────┘
```

---

### 4. PID Control Loop

```
RC Input Commands
     │
     ├─ rc_roll_cmd (-45° to +45°)
     ├─ rc_pitch_cmd (-45° to +45°)
     ├─ rc_yaw_cmd (-180° to +180°)
     └─ rc_throttle (0% to 100%)
     │
     ▼
┌────────────────────────────────────┐
│ Current State from AHRS            │
│ angle.roll, angle.pitch, angle.yaw │
└────────────────────────────────────┘
     │
     ▼
┌────────────────────────────────────┐
│ Error Calculation (Every 10ms)     │
│                                    │
│ err_roll = cmd_roll - angle.roll   │
│ err_pitch = cmd_pitch - angle.pitch│
│ err_yaw = cmd_yaw - angle.yaw      │
└────────────────────────────────────┘
     │
     ├─────────────────────┬─────────────────────┐
     │                     │                     │
     ▼                     ▼                     ▼
 ┌──────────┐          ┌──────────┐         ┌──────────┐
 │ PID_Roll │          │PID_Pitch │         │ PID_Yaw  │
 ├──────────┤          ├──────────┤         ├──────────┤
 │ Kp=1.5   │          │ Kp=1.5   │         │ Kp=2.0   │
 │ Ki=0.2   │          │ Ki=0.2   │         │ Ki=0.0   │
 │ Kd=0.4   │          │ Kd=0.4   │         │ Kd=0.1   │
 │ D-Gain   │          │ D-Gain   │         │ D-Gain   │
 │ Filter:α │          │ Filter:α │         │ Filter:α │
 │ = 0.5    │          │ = 0.5    │         │ = 0.5    │
 └──────────┘          └──────────┘         └──────────┘
     │                     │                     │
     ▼                     ▼                     ▼
 pid_out_roll         pid_out_pitch         pid_out_yaw
 (Roll moment)        (Pitch moment)        (Yaw moment)
     │                     │                     │
     └─────────────────────┴─────────────────────┘
                    │
                    ▼
┌──────────────────────────────────────┐
│ Motor Mixing Algorithm               │
│ (X-Quad configuration)               │
│                                      │
│ M1 = Thr + Roll + Pitch + Yaw        │
│ M2 = Thr - Roll + Pitch - Yaw        │
│ M3 = Thr + Roll - Pitch - Yaw        │
│ M4 = Thr - Roll - Pitch + Yaw        │
│                                      │
│ Motor Layout (X-configuration):      │
│      M1(FR)    M2(FL)                │
│         ╱────────╲                   │
│        ╱          ╲                  │
│       M3(RL)    M4(RR)               │
└──────────────────────────────────────┘
     │
     ├─ PWM_M1 (1000-2000 μs)
     ├─ PWM_M2 (1000-2000 μs)
     ├─ PWM_M3 (1000-2000 μs)
     └─ PWM_M4 (1000-2000 μs)
     │
     ▼
┌──────────────────────────────────────┐
│ Saturation & Safety Checks           │
│ - Constrain to [PWM_MIN, PWM_MAX]    │
│ - Emergency motor cutoff check       │
│ - Battery voltage monitoring         │
└──────────────────────────────────────┘
     │
     ├─ TIM2 → Motor 1 (Front-Right)
     ├─ TIM3 → Motor 2 (Front-Left)
     ├─ TIM4 → Motor 3 (Rear-Left)
     └─ TIM5 → Motor 4 (Rear-Right)
```

---

### 5. Main Loop Timing (1ms cycle)

```
System Clock: 84 MHz
Tick: 1 ms

┌─────────────────────────────────────────────────────────┐
│ MILLISECOND = 0 ms                                      │
├─────────────────────────────────────────────────────────┤
│ Task_Sensor (Priority: HIGH)                            │
│ ├─ Read MPU6050 (I2C1, ~1ms)                            │
│ ├─ Read QMC5883 (I2C1, ~1ms)                            │
│ ├─ Convert units & LPF                                  │
│ └─ Ready: accFiltered, gyroFiltered, mag               │
│                                                         │
│ Task_Motor_Drive (Priority: CRITICAL)                  │
│ └─ Update all 4 motor PWM outputs (from previous calc) │
│                                                         │
│ Time used: ~0.5ms                                       │
└─────────────────────────────────────────────────────────┘

┌─────────────────────────────────────────────────────────┐
│ MILLISECOND = 1 ms                                      │
├─────────────────────────────────────────────────────────┤
│ Task_Motor_Drive (repeated)                             │
│ Task_Sensor (repeated for 1ms cycle lock)              │
│ Time used: ~0.1ms                                       │
└─────────────────────────────────────────────────────────┘

┌─────────────────────────────────────────────────────────┐
│ MILLISECOND = 5 ms                                      │
├─────────────────────────────────────────────────────────┤
│ Task_Sensor (repeated)                                  │
│ Task_Motor_Drive (repeated)                             │
│ Task_AHRS (Priority: HIGH)                              │
│ ├─ Madgwick_Update(accel, gyro, mag)                    │
│ ├─ Calculate quaternion (q0, q1, q2, q3)               │
│ ├─ Convert to Euler angles                              │
│ └─ Store: angle.roll, angle.pitch, angle.yaw           │
│                                                         │
│ Time used: ~2ms                                         │
└─────────────────────────────────────────────────────────┘

┌─────────────────────────────────────────────────────────┐
│ MILLISECOND = 10 ms                                     │
├─────────────────────────────────────────────────────────┤
│ Task_Sensor (repeated)                                  │
│ Task_Motor_Drive (repeated)                             │
│ Task_AHRS (repeated)                                    │
│ Task_PID (Priority: MEDIUM)                             │
│ ├─ Calculate roll/pitch/yaw errors                      │
│ ├─ Run PID calculations (3 independent loops)           │
│ ├─ Motor mixing algorithm                               │
│ └─ Store: PWM_M1, PWM_M2, PWM_M3, PWM_M4               │
│                                                         │
│ Time used: ~1ms                                         │
└─────────────────────────────────────────────────────────┘

┌─────────────────────────────────────────────────────────┐
│ MILLISECOND = 20 ms                                     │
├─────────────────────────────────────────────────────────┤
│ Task_RC_Input (Priority: MEDIUM)                        │
│ ├─ Input capture from RC receiver                       │
│ ├─ Decode PPM/PWM signals                               │
│ └─ Store: rc_roll_cmd, rc_pitch_cmd, etc.              │
│                                                         │
│ Time used: ~0.5ms                                       │
└─────────────────────────────────────────────────────────┘

┌─────────────────────────────────────────────────────────┐
│ MILLISECOND = 50 ms                                     │
├─────────────────────────────────────────────────────────┤
│ Task_Com (Priority: LOW)                                │
│ ├─ Prepare telemetry packet (ANO or JSON)              │
│ ├─ Send over USART1 (115200 bps)                        │
│ └─ Example JSON:                                        │
│    {"roll":5.2,"pitch":-3.1,"yaw":120,"throttle":60}   │
│                                                         │
│ Time used: ~5-10ms                                      │
└─────────────────────────────────────────────────────────┘

┌─────────────────────────────────────────────────────────┐
│ MILLISECOND = 100 ms                                    │
├─────────────────────────────────────────────────────────┤
│ Task_Flash (Priority: LOW)                              │
│ ├─ Write calibration data to flash EEPROM              │
│ ├─ Store PID parameters                                 │
│ └─ Optional: Log sensor data                            │
│                                                         │
│ Time used: ~20-30ms (Flash write is slow!)              │
└─────────────────────────────────────────────────────────┘
```

---

### 6. I2C Communication Timeline

```
STM32F401 I2C Master (Clock: 400 kHz)
    I2C1: MPU6050, QMC5883
    I2C3: BMP180

Typical I2C Read Cycle (MPU6050):

0μs   ┌─ START condition
      │
50μs  ├─ Send device address (0x68) + R bit
      │
100μs ├─ MPU6050 responds with ACK
      │
      ├─ Send register address (0x3B = Accel X high byte)
      │
150μs ├─ MPU6050 sends ACK
      │
      ├─ Send START condition (repeated)
      │
      ├─ Send device address (0x68) + R bit
      │
200μs ├─ MPU6050 responds with ACK
      │
      ├─ Read data (6 bytes for Accel XYZ)
      │
250μs ├─ Send NACK + STOP condition
      │
      └─ Total time: ~250 μs

Total I2C transaction: ~1ms for all 3 sensors
```

---

### 7. Control System Block Diagram

```
┌──────────────┐
│ RC Receiver  │────────┐
│ (PWM Input)  │        │
└──────────────┘        │
                        │
                        ▼
        ┌───────────────────────────────┐
        │  RC PWM Decoder (RC_PWM.c)    │
        │ Extract: Roll, Pitch, Yaw, Th │
        └───────────────────────────────┘
                        │
        ┌───────────────┴───────────────┐
        │                               │
        ▼                               │
┌──────────────┐                    ┌────────────┐
│ Attitude     │                    │   AHRS     │
│ Target       │                    │   Sensor   │
│ (Θ_d)        │                    │  Fusion    │
└──────────────┘                    │            │
        │                           │  Madgwick  │
        │                           │  or        │
        │                           │  Mahony    │
        │                           └────────────┘
        │                                 │
        │                                 ▼
        │                           ┌──────────────┐
        │                           │ Current      │
        │                           │ Attitude (Θ) │
        └──────────┬────────────────┤              │
                   │                └──────────────┘
                   │                       ▲
                   │                       │
                   │       ┌───────────────┤
                   │       │               │
                   ▼       ▼               │
            ┌──────────────────┐           │
            │  Error (Θ_d - Θ) │           │
            │  ┌───────────────┤           │
            │  │ e_roll, e_pit │           │
            │  │ e_yaw         │           │
            │  └───────────────┘           │
            └──────────────────┘           │
                   │                       │
                   ▼                       │
        ┌─────────────────────────────┐   │
        │  3 × PID Controllers        │   │
        │  ┌─────────────────────┐    │   │
        │  │ Roll PID:           │    │   │
        │  │ u_r = Kp·e_r +      │    │   │
        │  │       Ki·∫e_r +     │    │   │
        │  │       Kd·(de_r/dt)  │    │   │
        │  └─────────────────────┤    │   │
        │  ┌─────────────────────┘    │   │
        │  │ Pitch & Yaw similar      │   │
        │  └─────────────────────────┘    │
        └──────────────────────────────────┘
                   │
        ┌──────────┼──────────┬──────────┐
        │          │          │          │
        ▼          ▼          ▼          ▼
    u_roll    u_pitch    u_yaw    throttle
        │          │          │          │
        └──────────┼──────────┼──────────┘
                   │
                   ▼
        ┌─────────────────────────────┐
        │  Motor Mixing Algorithm     │
        │  M1 = Thr + R + P + Y       │
        │  M2 = Thr - R + P - Y       │
        │  M3 = Thr + R - P - Y       │
        │  M4 = Thr - R - P + Y       │
        └─────────────────────────────┘
        ┌──────┬──────┬──────┬──────┐
        │      │      │      │      │
        ▼      ▼      ▼      ▼      │
    ┌────┐ ┌────┐ ┌────┐ ┌────┐   │
    │ESC1│ │ESC2│ │ESC3│ │ESC4│   │
    └────┘ └────┘ └────┘ └────┘   │
        │      │      │      │      │
        ▼      ▼      ▼      ▼      │
    ┌────┐ ┌────┐ ┌────┐ ┌────┐   │
    │MOT1│ │MOT2│ │MOT3│ │MOT4│   │
    └────┘ └────┘ └────┘ └────┘   │
                                    │
                  ┌─────────────────┘
                  │ (Feedback loop)
                  │
        ┌─────────┴──────────┐
        │   Quadcopter       │
        │   Dynamics         │
        │                    │
        │ Forces & Torques   │
        └─────────┬──────────┘
                  │
                  ▼
        ┌─────────────────────────────┐
        │ IMU Sensors (Accel, Gyro)   │
        │ + Compass (Magnetometer)    │
        │ + Barometer                 │
        └─────────────────────────────┘
                  │
                  └──────────► AHRS Fusion
```

---

### 8. Data Structure Relationships

```
┌─────────────────────────────────────────────┐
│         SensorData_t (Raw)                  │
│  ┌─────────────────────────────────────┐   │
│  │ int16_t Acel[3]                     │   │
│  │ int16_t Gyro[3]                     │   │
│  │ int16_t Mag[3]                      │   │
│  └─────────────────────────────────────┘   │
└─────────────────────────────────────────────┘
           │
           ▼
┌─────────────────────────────────────────────┐
│      Converted Data (Physical Units)        │
│  ┌─────────────────────────────────────┐   │
│  │ float acc[3]      (m/s²)            │   │
│  │ float gyro[3]     (rad/s)           │   │
│  │ float mag[3]      (μT)              │   │
│  │ float Pressure    (Pa)              │   │
│  │ float Temperature (°C)              │   │
│  └─────────────────────────────────────┘   │
└─────────────────────────────────────────────┘
           │
           ▼
┌─────────────────────────────────────────────┐
│      Filtered Data (LPF Applied)            │
│  ┌─────────────────────────────────────┐   │
│  │ float accFiltered[3]                │   │
│  │ float gyroFiltered[3]               │   │
│  └─────────────────────────────────────┘   │
└─────────────────────────────────────────────┘
           │
           ▼
┌─────────────────────────────────────────────┐
│     AHRS Output (Orientation)               │
│  ┌─────────────────────────────────────┐   │
│  │ struct {                            │   │
│  │   float roll      (rad or deg)      │   │
│  │   float pitch     (rad or deg)      │   │
│  │   float yaw       (rad or deg)      │   │
│  │   float rollrate  (rad/s)           │   │
│  │   float pitchrate (rad/s)           │   │
│  │   float yawrate   (rad/s)           │   │
│  │ } Angle                             │   │
│  └─────────────────────────────────────┘   │
└─────────────────────────────────────────────┘
           │
           ▼
┌─────────────────────────────────────────────┐
│      PID Controller State                   │
│  ┌─────────────────────────────────────┐   │
│  │ struct {                            │   │
│  │   float Kp, Ki, Kd                  │   │
│  │   float integral_error              │   │
│  │   float last_error                  │   │
│  │   float last_derivative             │   │
│  │   float output                      │   │
│  │ } PID_State                         │   │
│  └─────────────────────────────────────┘   │
└─────────────────────────────────────────────┘
           │
           ▼
┌─────────────────────────────────────────────┐
│    Motor Commands (PWM pulse widths)        │
│  ┌─────────────────────────────────────┐   │
│  │ uint16_t PWM_M1   (1000-2000 μs)   │   │
│  │ uint16_t PWM_M2   (1000-2000 μs)   │   │
│  │ uint16_t PWM_M3   (1000-2000 μs)   │   │
│  │ uint16_t PWM_M4   (1000-2000 μs)   │   │
│  └─────────────────────────────────────┘   │
└─────────────────────────────────────────────┘
```

---

### 9. Calibration & Parameter Storage

```
Flash Memory EEPROM Sector
(STM32F401: Sector 7, starting at 0x803F_0000)

┌────────────────────────────────────────┐
│  Header Signature: 0xDEADBEEF (4 bytes) │
├────────────────────────────────────────┤
│  Accel Calibration:                    │
│  ├─ Offset X: ±16g scale (4 bytes)    │
│  ├─ Offset Y: ±16g scale (4 bytes)    │
│  └─ Offset Z: ±16g scale (4 bytes)    │
├────────────────────────────────────────┤
│  Gyro Calibration:                     │
│  ├─ Bias X: ±250°/s scale (4 bytes)   │
│  ├─ Bias Y: ±250°/s scale (4 bytes)   │
│  └─ Bias Z: ±250°/s scale (4 bytes)   │
├────────────────────────────────────────┤
│  Magnetometer Calibration:             │
│  ├─ Hard-iron Offset X (4 bytes)      │
│  ├─ Hard-iron Offset Y (4 bytes)      │
│  └─ Hard-iron Offset Z (4 bytes)      │
├────────────────────────────────────────┤
│  PID Tuning Parameters:                │
│  ├─ Roll:  Kp, Ki, Kd (3×4 bytes)    │
│  ├─ Pitch: Kp, Ki, Kd (3×4 bytes)    │
│  └─ Yaw:   Kp, Ki, Kd (3×4 bytes)    │
├────────────────────────────────────────┤
│  LPF Alpha: 0.4f (4 bytes)             │
├────────────────────────────────────────┤
│  Configuration Flags (1 byte):         │
│  ├─ Bit 0: Use Madgwick (1) or Mahony │
│  ├─ Bit 1: Use ANO or JSON protocol   │
│  └─ Bits 2-7: Reserved                │
├────────────────────────────────────────┤
│  Checksum: CRC32 of all data (4 bytes) │
└────────────────────────────────────────┘

Total size: ~80 bytes (plenty of room)
```

---

## 10. System Constraints & Limits

```
├─ MCU: STM32F401XE @ 84 MHz
│  ├─ RAM: 64 KB (limiting factor)
│  └─ Flash: 256 KB
│
├─ Sensor Sampling Rate
│  ├─ Max: 1 kHz (1 ms)
│  └─ Practical: 100-200 Hz with fusion
│
├─ PWM Output
│  ├─ Frequency: 1 kHz
│  ├─ Resolution: 84 MHz / (1000 Hz × 16-bit) ≈ 1.26 μs/step
│  └─ 4 independent channels (TIM2, TIM3, TIM4, TIM5)
│
├─ I2C Bus
│  ├─ Speed: 400 kHz (Fast mode)
│  ├─ Max devices: 3 on I2C1 + 1 on I2C3
│  └─ Typical transaction: ~1 ms
│
├─ UART Telemetry
│  ├─ Baud: 115200 bps
│  ├─ Data rate: ~11.5 KB/s
│  ├─ Typical packet: ~50 bytes every 50ms
│  └─ Bandwidth used: ~0.8 KB/s
│
├─ PID Update Rate
│  ├─ Min: 50 Hz (20 ms)
│  ├─ Recommended: 100 Hz (10 ms)
│  └─ Max: 200 Hz (5 ms, but limited by I2C)
│
├─ AHRS Fusion Rate
│  ├─ Madgwick: 200 Hz recommended
│  └─ Mahony: 100-200 Hz recommended
│
└─ RC Input Sampling
   ├─ Standard: 50 Hz (20 ms)
   └─ Jitter tolerance: ±5 μs
```

---

**Document Version:** 1.0  
**Last Updated:** 2026-05-05  
**Project:** TOINAYM Quadcopter System  
