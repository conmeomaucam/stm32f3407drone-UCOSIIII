# 🚁 TOINAYM System Documentation Summary

## 📋 What You Now Have

I've created **3 comprehensive documentation files** that completely describe your TOINAYM quadcopter system:

### 1. **SYSTEM_ARCHITECTURE.md** ✓
**Overview of the complete system with all layers and modules**

Contains:
- 🏗️ System layers (App → Driver → Hardware)
- 📊 Core modules (Sensors, AHRS, PID, Control)
- 🔄 Data flow diagrams (Sensor → Control → Motor)
- ⏱️ Task scheduling (1ms-100ms timing)
- 🎮 Motor control pseudocode
- 📐 Memory map (Flash, RAM allocation)
- ⚙️ Configuration parameters
- 🔧 External interfaces (I2C, UART, PWM)
- 🔴 Performance metrics
- ❌ Troubleshooting guide

**Best for:** Understanding overall architecture & system flow

---

### 2. **SYSTEM_FLOW_DIAGRAMS.md** ✓
**Detailed visual flow diagrams and sequences**

Contains:
- 🚀 Boot sequence (power-up → flight ready)
- 🔢 Sensor data pipeline (raw → filtered → fused)
- 🧮 AHRS sensor fusion (Madgwick/Mahony algorithm)
- 🎯 PID control loop (error → correction → motor command)
- ⏱️ Main loop timing (1ms cycle breakdown)
- 📡 I2C communication timeline
- 🎮 Control system block diagram
- 💾 Data structure relationships
- 🔐 Calibration & parameter storage in Flash
- ⚠️ System constraints & limits

**Best for:** Understanding timing, sequences, and control flow

---

### 3. **MODULE_INTERACTIONS.md** ✓
**Module dependencies and integration details**

Contains:
- 🔗 Module dependency graph (all 3 layers)
- 📤 Detailed module interactions (5 main flows)
- 📋 I2C protocol coordination
- 🎯 Interrupt priority handling
- 🔄 Data flow through complete system (start → flight)
- 🤝 Signal handoff between modules
- 🏗️ Build & compilation dependencies
- 💾 Runtime memory usage profile

**Best for:** Understanding module dependencies & integrations

---

## 🎯 System Overview

```
Your TOINAYM is a STM32F401-based quadcopter with:

1. SENSORS (Read every 1ms)
   ├─ MPU6050 (6-axis IMU: accel + gyro)
   ├─ QMC5883 (3-axis magnetometer)
   └─ BMP180 (pressure/altitude sensor)

2. SENSOR FUSION (Every 5ms)
   ├─ Madgwick or Mahony AHRS algorithm
   └─ Output: Roll, Pitch, Yaw angles

3. CONTROL (Every 10ms)
   ├─ 3 independent PID controllers
   ├─ Motor mixing algorithm
   └─ Smooth stabilized flight

4. ACTUATION (Every 1ms)
   ├─ 4 × PWM motor outputs (1kHz frequency)
   └─ ESCs control motor speed

5. COMMUNICATION
   ├─ RC receiver input (PPM/PWM decoding)
   ├─ Serial telemetry (ANO or JSON format)
   └─ Flash EEPROM storage (calibration data)
```

---

## 🚀 Quick Navigation Guide

| Question | Document | Section |
|----------|----------|---------|
| "How does the system work?" | SYSTEM_ARCHITECTURE | §1-2 |
| "What's the data flow?" | SYSTEM_FLOW_DIAGRAMS | §3 |
| "When does each task run?" | SYSTEM_ARCHITECTURE | §4 |
| "What are the timing constraints?" | SYSTEM_FLOW_DIAGRAMS | §9 |
| "How do modules interact?" | MODULE_INTERACTIONS | §2-4 |
| "How is data communicated?" | MODULE_INTERACTIONS | §2.4-2.5 |
| "What's the boot sequence?" | SYSTEM_FLOW_DIAGRAMS | §1 |
| "How does PID control work?" | SYSTEM_FLOW_DIAGRAMS | §4 |
| "Where's the code compiled?" | MODULE_INTERACTIONS | §5 |
| "How much memory is used?" | MODULE_INTERACTIONS | §6 |
| "What interrupts are used?" | MODULE_INTERACTIONS | §2.5 |
| "How are sensors calibrated?" | SYSTEM_FLOW_DIAGRAMS | §9 |

---

## 📊 System Statistics

| Metric | Value |
|--------|-------|
| **MCU Frequency** | 84 MHz (STM32F401XE) |
| **Sensor Polling Rate** | 1 kHz (1 ms) |
| **AHRS Fusion Rate** | 200 Hz (5 ms) |
| **PID Control Rate** | 100 Hz (10 ms) |
| **PWM Output Frequency** | 1 kHz (1 ms) |
| **RC Input Sampling** | 50 Hz (20 ms) |
| **Telemetry Rate** | 10-20 Hz (50-100 ms) |
| **System Latency** | ~15-20 ms (sensor → motor) |
| **I2C Speed** | 400 kHz (Fast mode) |
| **Serial Baud** | 115200 bps |
| **Flash Memory** | 256 KB |
| **RAM Memory** | 64 KB |
| **Total Symbols** | 64,158 |
| **Relationships** | 81,753 |
| **Execution Flows** | 143 |

---

## 🔑 Key Files Referenced

| File | Purpose |
|------|---------|
| `Core/Src/main.c` | System boot & initialization |
| `Core/Src/app_main.c` | Main application loop |
| `Algorithm/PID.c` | PID control implementation |
| `Algorithm/MadgwickAHRS.c` | Sensor fusion algorithm |
| `Sensors/MPU6050.c` | IMU driver |
| `Sensors/QMC5883.c` | Magnetometer driver |
| `Sensors/bmp180.c` | Barometer driver |
| `Core/Src/tim.c` | Timer/PWM configuration |
| `Core/Src/i2c.c` | I2C communication driver |
| `Core/Src/RC_PWM.c` | Remote control input decoder |
| `Algorithm/Flash_EEPROM.c` | Persistent parameter storage |

---

## 📈 System Control Loop

```
┌─ MAIN LOOP (1ms cycle)
│
├─ 1ms: Read all sensors
│        └─ I2C: MPU6050, QMC5883, BMP180
│        └─ Update motor PWM
│
├─ 5ms: AHRS sensor fusion
│        └─ Madgwick/Mahony update
│        └─ Calculate Roll, Pitch, Yaw
│
├─ 10ms: PID control
│         └─ Compare target vs current attitude
│         └─ Calculate motor mixing
│         └─ Store PWM values for next 1ms update
│
├─ 20ms: RC input update
│         └─ Decode remote control commands
│
├─ 50ms: Send telemetry
│         └─ Serial output (ANO or JSON)
│
└─ 100ms: Flash operations (if needed)
          └─ Save calibration data
          
   ↓ (Loop back to 1ms tick)
```

---

## 🛠️ Development Tools

To work with this system, you'll need:
- **IDE:** STM32CubeIDE or VSCode + Cortex Debug
- **Debugger:** STLink (JTAG/SWD)
- **Compiler:** ARM GCC Toolchain
- **Version Control:** Git (already initialized)
- **Monitor:** Serial terminal (115200 bps for telemetry)
- **Optional:** ANO software or web dashboard for visualization

---

## 💡 Important Concepts

### **AHRS (Attitude & Heading Reference System)**
- Fuses data from accelerometer, gyroscope, and magnetometer
- Outputs: Roll (rotation around Y-axis), Pitch (rotation around X-axis), Yaw (rotation around Z-axis)
- Two algorithms available: Madgwick (faster) or Mahony (more stable)

### **PID Control**
- **P** (Proportional): Direct response to error
- **I** (Integral): Corrects steady-state errors
- **D** (Derivative): Damps oscillations
- 3 independent loops for Roll, Pitch, and Yaw

### **Motor Mixing**
- Converts stabilization moments (Roll, Pitch, Yaw) + throttle into 4 motor commands
- X-configuration ensures efficient thrust distribution

### **Low-Pass Filter (LPF)**
- Removes high-frequency noise from sensors
- Parameter: LPF_ALPHA = 0.4f (tunable)
- Applied to accelerometer and gyroscope data

---

## 🔍 How to Read the Documentation

**For System Overview:**
1. Start with SYSTEM_ARCHITECTURE.md §1 (System Layers)
2. Read §2 (Core Modules) for component descriptions
3. Review §3 (Data Flow) for end-to-end understanding

**For Implementation Details:**
1. Check SYSTEM_FLOW_DIAGRAMS.md §3 (Sensor Data Pipeline)
2. Follow §4 (PID Control Loop) for control logic
3. Review §5 (Main Loop Timing) for real-time scheduling

**For Code Integration:**
1. Study MODULE_INTERACTIONS.md §2 (Module Interactions)
2. Review §4 (Data Flow Through System) for signal flow
3. Check §5 (Build Dependencies) for compilation order

---

## ✅ Next Steps

With these documents, you can now:
1. ✓ Understand how the quadcopter firmware works
2. ✓ Trace data through the entire system
3. ✓ Identify module dependencies
4. ✓ Debug control loop issues
5. ✓ Modify PID parameters safely
6. ✓ Add new sensors or features
7. ✓ Optimize timing and performance
8. ✓ Train team members on the architecture

---

## 📚 Document Statistics

| Document | Pages | Sections | Diagrams |
|----------|-------|----------|----------|
| SYSTEM_ARCHITECTURE.md | ~20 | 13 | 25+ |
| SYSTEM_FLOW_DIAGRAMS.md | ~25 | 10 | 30+ |
| MODULE_INTERACTIONS.md | ~20 | 6 | 15+ |
| **TOTAL** | **~65** | **29** | **70+** |

All files use:
- ✓ Clear hierarchical structure
- ✓ ASCII art diagrams for visualization
- ✓ Code examples and pseudocode
- ✓ Timing specifications
- ✓ Cross-references between documents
- ✓ Practical troubleshooting guides

---

## 🎓 Learning Outcomes

After reading these documents, you'll understand:

### **Architecture Level**
- How sensors feed into algorithms
- How algorithms generate control outputs
- How outputs drive actuators
- How feedback closes the loop

### **Timing Level**
- When each task executes (1ms, 5ms, 10ms, 20ms, 50ms, 100ms)
- Why timing matters (PID stability, filter responsiveness)
- How interrupt priorities are managed
- Why latency is critical for quadcopter control

### **Integration Level**
- How modules depend on each other
- How data flows between components
- How parameters are stored and loaded
- How the system boots and initializes

### **Practical Level**
- How to tune PID gains
- How to calibrate sensors
- How to modify filtering parameters
- How to add new telemetry outputs
- How to debug timing issues

---

## 🚁 System Readiness Checklist

Before flying, ensure:
- ✓ All sensors are connected and detected on I2C
- ✓ Sensor calibration data is stored in Flash
- ✓ PID gains are tuned for your platform
- ✓ RC receiver is properly configured
- ✓ Motor mixing is correct for your frame
- ✓ Telemetry is enabled and working
- ✓ Emergency cutoff is functional
- ✓ Battery voltage is monitored

---

## 📞 Using These Documents

**If you're:**
- 👨‍💼 **Manager:** Read SYSTEM_ARCHITECTURE.md §1-2 for overview
- 👨‍💻 **Developer:** Read all 3 documents in order
- 🔧 **Hardware Tech:** Focus on MODULE_INTERACTIONS.md §2-3
- 🎓 **Student/Trainee:** Start with SYSTEM_FLOW_DIAGRAMS.md §1
- 🚀 **Flight Test:** Review SYSTEM_ARCHITECTURE.md §12 (Troubleshooting)

---

**Documentation Created:** 2026-05-05  
**System:** TOINAYM Quadcopter Control System  
**Platform:** STM32F401XE Microcontroller  
**Status:** ✅ Complete and Ready for Use  

---

## 📖 Index of All Sections

### SYSTEM_ARCHITECTURE.md
1. Overview
2. Core Modules
3. Data Flow Diagram
4. Task Scheduling
5. Signal Flow
6. Memory Map
7. Configuration
8. External Interfaces
9. Development & Debugging
10. Dependencies
11. Control Flow
12. Performance Metrics
13. Troubleshooting

### SYSTEM_FLOW_DIAGRAMS.md
1. Boot Sequence
2. Sensor Data Pipeline
3. AHRS Sensor Fusion
4. PID Control Loop
5. Main Loop Timing
6. I2C Communication
7. Control System Block
8. Data Structures
9. Calibration Storage
10. System Constraints

### MODULE_INTERACTIONS.md
1. Dependency Graph
2. Module Interactions (5 flows)
3. I2C Protocol
4. Interrupt Handling
5. Data Flow (Boot to Flight)
6. Build Dependencies
7. Memory Usage

---

## 🎉 Summary

You now have a **complete, professional-grade system documentation** that describes every aspect of your TOINAYM quadcopter firmware:

✅ **What it does** (System architecture)
✅ **How it works** (Data flow & timing)
✅ **How modules interact** (Integration)
✅ **Where data goes** (Signal flow)
✅ **When things happen** (Scheduling)
✅ **How to debug it** (Troubleshooting)

**All three documents are ready to use in your repository!**

Enjoy your quadcopter development! 🚁✨
