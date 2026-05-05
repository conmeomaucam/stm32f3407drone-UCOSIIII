# GEMINI.md — Knowledge Base: Quadcopter STM32F401 + uC/OS-III

> **Cập nhật lần cuối: 29/03/2026.**
> **Tài liệu này được cập nhật để ghi lại quá trình tái cấu trúc (refactor) driver đọc tín hiệu RC, chuyển từ phương pháp EXTI sang Timer Input Capture để tăng độ chính xác và giảm tải cho CPU.**

---

## 1. TỔNG QUAN DỰ ÁN

| Thành phần | Chi tiết |
|---|---|
| **MCU** | STM32F401RET6 (Cortex-M4, 84MHz) |
| **Clock** | HSI 16MHz → PLL (M=8, N=84, P=2) → SYSCLK = 84MHz |
| **Flash / RAM**| 512KB Flash / 96KB RAM |
| **RTOS** | uC/OS-III |
| **Toolchain** | `arm-none-eabi-gcc` (Makefile-based project) |
| **Linker Script**| `STM32F401XX_FLASH.ld` |
| **Lưu ý** | Board mạch không hàn ra các chân của Port D. |

--- scl pb6 sda pb7 

## 2. CẤU HÌNH PHẦN CỨNG (PINOUT)

### 2.1 Tín hiệu điều khiển (RC PWM Input)
- **Phương pháp:** **Timer Input Capture**.
- **Nguyên lý:** Mỗi kênh PWM từ máy thu RC được nối vào một chân có chức năng Timer Input Capture. Timer được cấu hình để bắt cả cạnh lên và cạnh xuống của xung. Ngắt timer sẽ được kích hoạt, và trong ISR, ta sẽ đọc giá trị của bộ đếm (counter) để tính toán độ rộng xung (pulse width).
- **Phân bổ Timer:**
    - **TIM1 (16-bit):** 4 kênh
    - **TIM2 (32-bit):** 3 kênh
- **Chi tiết kênh:** 

| Kênh | Chức năng | Timer | Kênh TIM | Chân (Pin) |
|:---:|---|---|:---:|---|
| **1** | Throttle | `TIM2` | `CH1` | `PA0` |
| **2** | Roll | `TIM2` | `CH2` | `PA1` |
| **3** | Pitch | `TIM1` | `CH1` | `PA8` |
| **4** | Yaw | `TIM1` | `CH2` | `PA9` |
| **5** | Aux 1 (Không dùng) | `TIM1` | `CH3` | `PA10`|
| **6** | **Arm/Disarm** | `TIM1` | `CH4` | `PA11`|
| **7** | Aux 2 | `TIM2` | `CH3` | `PB10`|

### 2.2 Tín hiệu động cơ (Motor PWM Output)
| Kênh | Động cơ | Timer | Kênh TIM | Chân (Pin) |
|:---:|---|---|:---:|---|
| **1** | Motor 1 | `TIM3` | `CH1` | `PA6` |
| **2** | Motor 2 | `TIM3` | `CH2` | `PA7` |
| **3** | Motor 3 | `TIM3` | `CH3` | `PB0` |
| **4** | Motor 4 | `TIM3` | `CH4` | `PB1` |

### 2.3 Cảm biến & Giao tiếp
| Giao tiếp | Chức năng | Chi tiết | Chân (Pin) |
|---|---|---|---|
| **I2C1** | Đọc cảm biến | 400kHz. MPU6050 (Gyro/Accel), HMC5883L (Mag) | `PB6` (SCL), `PB7` (SDA) |
| **USART2** | Debug Console| 115200, 8N1. Dùng cho `printf`. | `PA2` (TX), `PA3` (RX) |

> ⚠️ **Lưu ý MPU6050**: Chip trên board trả về `WHO_AM_I = 0x70` (MPU6500), không phải 0x68. Địa chỉ I2C vẫn là `0x68`.

---

## 3. KIẾN TRÚC PHẦN MỀM

### 3.1 Driver `RC_PWM.c` (Input Capture)
Đây là driver cốt lõi cho việc nhận tín hiệu điều khiển.

- **File Header:** `Core/Inc/RC_PWM.h`
- **File Source:** `Core/Src/RC_PWM.c`
- **Biến toàn cục:** `volatile uint16_t rc_pwm_values[7];`
- **Nguyên lý hoạt động chi tiết:**
    1. **Khởi tạo (`RC_PWM_Init`)**:
        - Cấu hình GPIO cho 7 pin input.
        - Cấu hình TIM1 và TIM2 ở chế độ Input Capture.
        - **Kỹ thuật:** Mỗi kênh timer (ví dụ TIM1_CH1) được cấu hình để bắt sự kiện ở **cạnh lên (rising edge)**.
        - Bật ngắt cho các kênh capture tương ứng (`HAL_TIM_IC_Start_IT`).
    2. **Xử lý ngắt (`HAL_TIM_IC_CaptureCallback`)**:
        - Khi một ngắt capture xảy ra, callback này sẽ được gọi.
        - **Nếu là cạnh lên**:
            - Ghi lại giá trị của counter (`capture_value`).
            - Chuyển cấu hình của kênh đó sang bắt **cạnh xuống (falling edge)**.
        - **Nếu là cạnh xuống**:
            - Đọc giá trị của counter (`capture_value`).
            - Tính toán độ rộng xung: `pulse_width = capture_value_falling - capture_value_rising`.
            - Xử lý trường hợp bộ đếm (counter) bị tràn (overflow).
            - Lưu giá trị `pulse_width` (trong khoảng 1000-2000µs) vào mảng `rc_pwm_values`.
            - Chuyển cấu hình của kênh đó về lại bắt **cạnh lên**.
- **Ưu điểm:** Chính xác, sử dụng tài nguyên timer của chip, giảm gánh nặng xử lý cho CPU so với phương pháp EXTI.

### 3.2 Luồng khởi động (Boot Flow)
```
main()
  ├── ... (HAL & Clock Init)
  ├── MX_GPIO_Init()
  ├── MX_I2C1_Init()
  ├── MX_TIM1_Init()        // Cấu hình cơ bản (CubeMX)
  ├── MX_TIM2_Init()        // Cấu hình cơ bản (CubeMX)
  ├── MX_TIM3_Init()        // Motor PWM Output
  ├── MX_USART2_UART_Init() // Debug
  ├── OSInit() & OSTaskCreate(Task_Startup)
  └── OSStart()

Task_Startup (chạy 1 lần)
  ├── RC_PWM_Init()         // Khởi động driver Input Capture
  ├── PWM_Init()            // Khởi động PWM cho động cơ
  ├── ... (Sensor & PID Init)
  ├── OSTimeDlyHMSM(2s)     // Chờ ESC ổn định
  ├── ... (Tạo các task chính)
  └── OSTaskDel(self)
```

---

## 4. SƠ ĐỒ KHỐI VÀ LUỒNG HOẠT ĐỘNG (DIAGRAMS & FLOWS)

### 4.1 Sơ đồ khối tổng thể hệ thống (System Architecture)

```mermaid
graph TD
    subgraph Khối Nhận Tín Hiệu (Input Capture)
        RC[Tay điều khiển RC]
        RC_CH{7 Kênh Tín Hiệu\nThrottle, Roll, Pitch, Yaw,\nArm/Disarm, Aux}
        RC -->|Input Capture\nTIM1 & TIM2| RC_CH
    end

    subgraph Khối Cảm Biến & Tiền Xử Lý (Sensors & DSP)
        I2C[Giao tiếp I2C\nPB6, PB7]
        MPU[MPU6050 / MPU6500\nGyro & Accel]
        BARO[Khí áp kế / La bàn\nMS5611 / HMC5883L]
        CALIB[Hiệu chuẩn Calibration\nTính sai số tĩnh, bù nhiễu]
        FILTER[Lọc nhiễu DSP\nFIR Interpolate / LPF]
        
        I2C --> MPU
        I2C --> BARO
        MPU --> CALIB
        BARO --> CALIB
        CALIB --> FILTER
    end

    subgraph Khối Điều Khiển Bay (Flight Control - PID)
        SETPOINT[Góc/Vận tốc mong muốn\nTừ RC]
        ESTIMATE[Trạng thái thực tế\nTừ Cảm biến]
        PID_CORE[Bộ điều khiển PID\nTính toán Cascade PID]
        
        RC_CH --> SETPOINT
        FILTER --> ESTIMATE
        SETPOINT --> PID_CORE
        ESTIMATE --> PID_CORE
    end

    subgraph Khối Trộn Kênh & Đầu Ra (Motor Output)
        MIXER[Motor Mixing\nCộng/Trừ lực theo cấu hình Quad-X]
        SAFETY[Arming / Disarm\nChốt an toàn]
        PWM_OUT[Xuất PWM động cơ\nPWM.c - TIM3]
        ESC[4 Động cơ\nFR, RR, RL, FL]
        
        PID_CORE --> MIXER
        RC_CH -. "CH6 (Arm/Disarm)" .-> SAFETY
        MIXER --> SAFETY
        SAFETY --> PWM_OUT
        PWM_OUT -->|PA6, PA7, PB0, PB1| ESC
    end

    subgraph Hệ Điều Hành & Khác (OS & Utilities)
        RTOS[uC/OS-III\nQuản lý luồng, ngắt, độ trễ]
        DEBUG[USART2 Console / ANO\nIn log, Debug, Telemetry]
    end
```

### 4.2 Luồng xử lý dữ liệu điều khiển bay (Flight Control Data Flow)

```mermaid
sequenceDiagram
    participant RC as RC Receiver
    participant TIM as Timer (Input Capture)
    participant SENS as MPU6050 & Lọc số
    participant PID as Bộ PID (Cascade)
    participant MIX as Trộn Kênh (Motor Mix)
    participant PWM as Động cơ (PWM Output)

    RC->>TIM: Gửi xung PWM điều khiển (1-2ms)
    TIM->>TIM: Đo độ rộng xung, lưu vào rc_pwm_values
    SENS->>SENS: Đọc dữ liệu Gia tốc & Vận tốc góc thô
    SENS->>SENS: Hiệu chuẩn & Lọc nhiễu (FIR / LPF)
    TIM->>PID: Gửi Tín hiệu Ga & Góc mong muốn
    SENS->>PID: Gửi Góc nghiêng & Tốc độ góc thực tế
    PID->>PID: Vòng ngoài (Góc) tính Tốc độ góc mong muốn
    PID->>PID: Vòng trong (Tốc độ góc) tính Lượng bù động cơ
    PID->>MIX: Cấp lượng bù Roll, Pitch, Yaw & Ga tổng
    MIX->>MIX: Cộng/trừ lượng bù cho 4 động cơ (Quad-X)
    MIX->>PWM: Giới hạn biên độ (1000-2000us)
    PWM->>PWM: Nạp vào thanh ghi CCR xuất PWM tới ESC
```

---

## 5. KẾ HOẠCH HIỆN TẠI (TODO)

1.  **[Hoàn thành]** Phân tích lại toàn bộ dự án để có cái nhìn tổng quan.
2.  **[Hoàn thành]** Cập nhật và chi tiết hóa file GEMINI.md theo kiến trúc mới.
3.  **[Hoàn Thành ]**  file `Core/Inc/RC_PWM.h` cho phù hợp với phương pháp Input Capture.
4.  **[Hoàn Thành]**  file `Core/Src/RC_PWM.c` để triển khai logic Input Capture trên TIM1 và TIM2.

5 chưa arming được các esc để nó hiểu tín hiệu

6 . IN  dữ liệu motor mixing 4 động cơ trong file ALgorithm PID bằng chuẩn ano protocol viết trong serial.c in ra bằng taskcom xem xét sử dụng DMA usart2
.




                 TRƯỚC (FRONT - Hướng mũi máy bay)

   Động cơ 4 (Front-Left)                 Động cơ 1 (Front-Right)
   Chân tín hiệu: PB1                     Chân tín hiệu: PA6
   Chiều quay: CCW ↺                      Chiều quay: CW ↻ 
   (Ngược chiều kim đồng hồ)              (Cùng chiều kim đồng hồ)
                       \                 /
                        \               /
                         \             /    
                          +-----------+
                         |   STM32   |  <-- (Mũi tên trên bo mạch/cảm biến hướng về trước)
                         |   F401    |
                          +-----------+
                         /             \
                        /               \
                       /                 \
   Động cơ 3 (Rear-Left)                  Động cơ 2 (Rear-Right)
   Chân tín hiệu: PB0                     Chân tín hiệu: PA7
   Chiều quay: CW ↻                       Chiều quay: CCW ↺
   (Cùng chiều kim đồng hồ)               (Ngược chiều kim đồng hồ)

                 SAU (REAR - Hướng đuôi máy bay)

---

## 6. CÂU HỎI VÀ TRẢ LỜI (Q&A) VỀ IPC TRONG DỰ ÁN

Dưới đây là danh sách các câu hỏi và trả lời chuyên sâu về cách hệ điều hành thời gian thực (uC/OS-III) quản lý giao tiếp giữa các luồng (IPC) trong mã nguồn Quadcopter này:

### Q1: Tại sao lại cần biến `IICMutex` (Mutex) khi giao tiếp với cảm biến?
**Trả lời:**
Trong dự án có ít nhất 2 Task cần dùng bộ I2C1 phần cứng: `Task_Sensor` (đọc MPU6050, QMC5883 ở tần số rất cao 250Hz) và `Task_Telemetry` (đọc BMP180 ở tần số thấp). 
Nếu không có Mutex, `Task_Sensor` đang gửi dở địa chỉ cho MPU6050 thì OS chuyển quyền (context switch) sang `Task_Telemetry` khiến nó cũng đẩy dữ liệu vào I2C1. Điều này làm xung đột tín hiệu, rác dữ liệu và có thể gây treo cứng (Lockup) bus I2C. `OSMutexPend(&IICMutex)` đảm bảo tại một thời điểm, chỉ 1 luồng được độc quyền nắm giữ phần cứng I2C1.

### Q2: Tại sao phải dùng Mutex thay vì Semaphore thông thường cho I2C?
**Trả lời:**
Vì Mutex trong uC/OS-III có cơ chế **Priority Inheritance (Kế thừa độ ưu tiên)** giúp chống lại hiện tượng "Đảo ngược độ ưu tiên" (Priority Inversion).
Giả sử `Task_Telemetry` (ưu tiên thấp) đang giữ I2C. Lập tức `Task_Sensor` (ưu tiên cao) thức dậy và cũng muốn lấy I2C. OS sẽ tạm thời "nâng" độ ưu tiên của `Task_Telemetry` lên bằng với `Task_Sensor` để nó chạy thật nhanh, giải phóng I2C sớm nhất có thể, không làm trễ nải tiến trình đo lường quan trọng của máy bay. Semaphore thông thường không làm được điều này.

### Q3: `SensorData_Q` (Message Queue) mang lại lợi ích gì so với việc dùng thẳng biến toàn cục?
**Trả lời:**
Trong `app_main.c`, `Task_Sensor` dùng `OSQPost` để đẩy struct dữ liệu vào `SensorData_Q`, và `Task_Angel` dùng `OSQPend` để lấy ra.
1. **Đồng bộ hóa (Synchronization):** `Task_Angel` sẽ bị block (ngủ) hoàn toàn tại lệnh `OSQPend` và không tốn CPU. Nó chỉ được OS đánh thức ĐÚNG vào khoảnh khắc `Task_Sensor` vừa lấy xong một mẫu dữ liệu tươi mới. Điều này ép vòng lặp PID chạy chính xác cùng tần số với Sensor (250Hz).
2. **An toàn dữ liệu:** Việc dùng mảng vòng `sensor_pool` và Queue giúp dữ liệu gia tốc/góc không bị xé rách (Tearing) do hiện tượng một Task đang ghi thì Task kia nhảy vào đọc.

### Q4: Đẩy dữ liệu vào Queue từ bên trong Ngắt (như `USART2_IRQHandler` trong `Serial.c`) có vi phạm nguyên tắc RTOS không?
**Trả lời:**
**Không**, nếu dùng đúng các hàm cho phép gọi trong ngắt. uC/OS-III hỗ trợ đẩy Queue từ ISR thông qua `OSQPost()` kết hợp với việc khai báo `OSIntEnter()` và `OSIntExit()`. 
Thực tế, đây là mô hình thiết kế tối ưu (**Top-half / Bottom-half**). Ngắt (Top-half) chỉ làm việc cực nhẹ: hứng từng byte từ thanh ghi DR, lưu vào buffer và ném vào `Router_Q`. Việc bóc tách chuỗi JSON, atof() nặng nề (Bottom-half) được nhường lại cho `Task_Router` chạy ở bên ngoài ngắt, giúp hệ thống không bị "nghẽn" mất các ngắt quan trọng khác.

### Q5: `g_FlightReadinessFlags` (Event Flag) trong file `Calibration.c` hoạt động như thế nào?
**Trả lời:**
Event Flag là cờ sự kiện. Khi máy bay khởi động, quá trình lấy mẫu hiệu chuẩn Gyro/Accel mất khoảng 200 mẫu (vài trăm mili-giây). Hàm `PrepareData()` sẽ dùng `OSFlagPost()` bật bit `FLIGHT_FLAG_IMU_CALIBRATED` lên để loan báo toàn hệ thống rằng: "Cảm biến đã hiệu chuẩn xong, góc đã chính xác". 
Các Task khác chịu trách nhiệm nháy LED, phát còi bíp, hoặc cho phép động cơ Arming có thể dùng `OSFlagPend` để đợi cờ này bật lên mới cho phép thực thi, đảm bảo an toàn tuyệt đối.

---

## 7. MÔ HÌNH TƯƠNG TÁC LUỒNG VÀ IPC (ASCII ART)

Sơ đồ dưới đây mô tả cách các Task trong hệ điều hành uC/OS-III tương tác với nhau và với ngắt phần cứng thông qua các cơ chế IPC: **Message Queue**, **Mutex**, **Event Flag**, và **Critical Section**.

```text
                          +-----------------------------------+
                          |     HARDWARE INTERRUPTS (ISR)     |
                          +-----------------------------------+
                             |                             |
                     [UART2 RX ISR]                 [TIM1/TIM2 IC ISR]
                             |                             |
                 (OSQPost)   |                             | (Updates)
                             v                             v
                       [ Router_Q ]                [ rc_pwm_values[] ]
                       (Msg Queue)                 (Global Variables )
                             |                             |
  ===========================|=============================|===========================
   uC/OS-III RTOS TASKS      |                             |
  ===========================|=============================|===========================
                             | (OSQPend)                   | (Reads)
                             v                             v
  +-----------------+                 +-----------------------------------------+
  |   Task_Router   |                 |               Task_Angel                |
  |   (Prio: 14)    |                 |               (Prio: 12)                |
  +-----------------+                 +-----------------------------------------+
           |                                ^   |                      |
           | (CPU_CRITICAL)                 |   |                      |
           +--> [ Global PID Params ] <-----+   | (OSFlagPost)         | (PWM Output)
                                                v                      v
                                      [g_FlightReadinessFlags]    [ TIM3 PWM ]
                                            (Event Flag)               |
                                                                       v
                                                                   (Motors)

                                      [ SensorData_Q ]
                                        (Msg Queue)
                                             ^
                                             | (OSQPost @ 250Hz)
  +-----------------+                 +-----------------------------------------+
  | Task_Telemetry  |                 |               Task_Sensor               |
  |   (Prio: 13)    |                 |               (Prio: 11)                |
  +-----------------+                 +-----------------------------------------+
           |                                             |
           | (OSMutexPend)                 (OSMutexPend) |
           +--------------------+------------------------+
                                |
                           [ IICMutex ]
                             (Mutex)
                                |
  ==============================|======================================================
   HARDWARE PERIPHERALS         v
  ==============================|======================================================
                             [ I2C1 ] ---> MPU6050, QMC5883, BMP180
```

**Ghi chú các luồng tương tác chính:**
1. **Ngắt UART -> `Task_Router`**: ISR hứng từng byte từ Web Dashboard, đẩy vào `Router_Q`. `Task_Router` tỉnh dậy, lấy chuỗi ra xử lý, và dùng vùng tranh chấp (Critical Section) để ghi đè an toàn vào các hệ số PID toàn cục.
2. **`Task_Sensor` -> `Task_Angel`**: Khối cảm biến thu thập số liệu thô ở tần số cao 250Hz. Đóng gói vào `SensorData_Q`. `Task_Angel` đang đợi ở đầu kia sẽ tỉnh dậy ngay lập tức, tính toán PID và xuất xung ra 4 động cơ.
3. **Tranh chấp `I2C1`**: `Task_Sensor` và `Task_Telemetry` (đọc nhiệt độ/khí áp chậm hơn) cùng chọc xuống I2C1. Biến `IICMutex` đóng vai trò "lính gác", đảm bảo không bên nào giẫm chân lên tín hiệu của bên kia.

---

## 7. SƠ ĐỒ KHỐI CHỨC NĂNG HỆ THỐNG (FUNCTIONAL BLOCK DIAGRAM)

### 7.1 Tổng số khối chức năng: **7 Khối Chính**

Dự án Quadcopter STM32F401 được chia thành 7 khối chức năng chính:

1. **RC Input Capture** (TIM1, TIM2): Nhận 7 kênh PWM điều khiển từ máy thu
2. **Sensor I2C Reading** (250Hz): Đọc MPU6050, QMC5883, BMP180 qua I2C1
3. **Signal DSP & Filtering**: Hiệu chuẩn + LPF khử rung động cơ
4. **PID Flight Control** (Cascade): Điều khiển góc & tốc độ góc
5. **Motor Mixer** (Quad-X): Trộn 3 tín hiệu thành 4 động cơ
6. **PWM Output/ESC** (TIM3): Xuất xung 50Hz cho ESC động cơ
7. **RTOS Kernel & IPC**: uC/OS-III quản lý 6 task + 5 đối tượng đồng bộ

### 7.2 Sơ Đồ Khối Chức Năng Chi Tiết (Detailed Block Diagram)

```
╔═══════════════════════════════════════════════════════════════════════════════╗
║                    HỆ THỐNG ĐIỀU KHIỂN BAY QUADCOPTER F401                    ║
║                         7 FUNCTIONAL BLOCKS ARCHITECTURE                      ║
╚═══════════════════════════════════════════════════════════════════════════════╝

┏━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━┓
┃ ┌────────────────────────────────────────────────────────────────────────┐  ┃
┃ │ KHỐI 1: RC INPUT CAPTURE (TIM1 & TIM2 - Input Capture Mode)            │  ┃
┃ ├────────────────────────────────────────────────────────────────────────┤  ┃
┃ │ Đầu vào: 7 kênh PWM từ máy thu RC (50Hz)                               │  ┃
┃ │ ┌─────────────────────────────────────────┐                            │  ┃
┃ │ │ PA0 (TIM2_CH1) ──┐                       │                           │  ┃
┃ │ │ PA1 (TIM2_CH2) ──│─→ [IC Capture]       │                           │  ┃
┃ │ │ PA8 (TIM1_CH1) ──│   Measure Pulse      │                           │  ┃
┃ │ │ PA9 (TIM1_CH2) ──│   Width              │                           │  ┃
┃ │ │ PA10(TIM1_CH3) ──│   ISR Trigger @     │                           │  ┃
┃ │ │ PA11(TIM1_CH4) ──│   Rising/Falling    │                           │  ┃
┃ │ │ PB10(TIM2_CH3) ──┘   Edge               │                           │  ┃
┃ │ └─────────────────────────────────────────┘                            │  ┃
┃ │ Đầu ra: rc_pwm_values[7] (1000-2000µs, 16-bit)                        │  ┃
┃ │ - Ch0: Throttle (GA)                                                   │  ┃
┃ │ - Ch1: Roll (LĂNG NGANG)                                               │  ┃
┃ │ - Ch2: Pitch (TÂY NGHIÊNG)                                             │  ┃
┃ │ - Ch3: Yaw (QUAY)                                                      │  ┃
┃ │ - Ch4: Aux1 (Không dùng)                                               │  ┃
┃ │ - Ch5: Arm/Disarm (KHÓA/MỞ)                                            │  ┃
┃ │ - Ch6: Aux2 (Không dùng)                                               │  ┃
┃ │ Tần số: 50Hz | Độ phân giải: ±1µs                                       │  ┃
┃ │ Ưu điểm: Không dùng CPU tính toán, Timer xử lý độc lập                 │  ┃
┃ └────────────────────────────────────────────────────────────────────────┘  ┃
┗━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━┛
                                      ↓
                         (rc_pwm_values[] - Volatile)
                                      ↓
┏━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━┓
┃ ┌────────────────────────────────────────────────────────────────────────┐  ┃
┃ │ KHỐI 2: SENSOR I2C READING (I2C1 @ 400kHz - Task_Sensor, 250Hz)        │  ┃
┃ ├────────────────────────────────────────────────────────────────────────┤  ┃
┃ │ Giao tiếp I2C1 (PB6=SCL, PB7=SDA):                                      │  ┃
┃ │ ┌──────────────────────────────────────┐                               │  ┃
┃ │ │ +─────────────┐   +─────────────┐   │                               │  ┃
┃ │ │ │ MPU6050     │   │ QMC5883     │   │                               │  ┃
┃ │ │ │ 0x68        │   │ 0x0D        │   │                               │  ┃
┃ │ │ ├─────────────┤   ├─────────────┤   │                               │  ┃
┃ │ │ │ Accel X/Y/Z │   │ Mag X/Y/Z   │   │                               │  ┃
┃ │ │ │ Gyro X/Y/Z  │   │ (3-axis)    │   │                               │  ┃
┃ │ │ │ 16-bit      │   │ 16-bit      │   │                               │  ┃
┃ │ │ └─────────────┘   └─────────────┘   │                               │  ┃
┃ │ │                   ┌─────────────┐   │                               │  ┃
┃ │ │                   │ BMP180      │   │                               │  ┃
┃ │ │                   │ 0x77        │   │                               │  ┃
┃ │ │                   ├─────────────┤   │                               │  ┃
┃ │ │                   │ Temp/Pressure│  │                               │  ┃
┃ │ │                   │ (Slow)      │   │                               │  ┃
┃ │ │                   └─────────────┘   │                               │  ┃
┃ │ └──────────────────────────────────────┘                               │  ┃
┃ │                                                                         │  ┃
┃ │ Bảo vệ: [IICMutex] với Priority Inheritance                            │  ┃
┃ │ Đầu ra: Acel[3], Gyro[3], Mag[3] (int16_t, 16-bit thô)                │  ┃
┃ │ Tần số: 250Hz | Fail-safe: Timeout 20ms → Cắt ga                      │  ┃
┃ │ Ưu điểm: I2C1 được bảo vệ, Task_Telemetry không xung đột              │  ┃
┃ └────────────────────────────────────────────────────────────────────────┘  ┃
┗━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━┛
                                      ↓
                    (OSQPost SensorData_Q - Queue)
                                      ↓
┏━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━┓
┃ ┌────────────────────────────────────────────────────────────────────────┐  ┃
┃ │ KHỐI 3: SIGNAL DSP & FILTERING (Task_Angel, 250Hz)                     │  ┃
┃ ├────────────────────────────────────────────────────────────────────────┤  ┃
┃ │ Đầu vào: Acel[3], Gyro[3], Mag[3] (thô từ cảm biến)                   │  ┃
┃ │                                                                         │  ┃
┃ │ ┌──────────────────────────┐  ┌──────────────────────────┐            │  ┃
┃ │ │ STEP 1: Calibration      │  │ STEP 2: Unit Conversion  │            │  ┃
┃ │ ├──────────────────────────┤  ├──────────────────────────┤            │  ┃
┃ │ │ Acel -= Offset           │  │ acc[0] = Acel[0] / 16384 │            │  ┃
┃ │ │ Acel *= Scale            │  │ gyro[0] = Gyro[0] * 3.14 │            │  ┃
┃ │ │ Gyro -= Offset           │  │         / 180 / 16.4     │            │  ┃
┃ │ │ Gyro *= Scale            │  │ mag[0] = Mag[0] * calib  │            │  ┃
┃ │ └──────────────────────────┘  └──────────────────────────┘            │  ┃
┃ │                                       ↓                                 │  ┃
┃ │ ┌──────────────────────────────────────────────────────┐               │  ┃
┃ │ │ STEP 3: Low-Pass Filter (LPF) - Khử Rung Động Cơ    │               │  ┃
┃ │ ├──────────────────────────────────────────────────────┤               │  ┃
┃ │ │ gyroFiltered[i] = 0.6*old + 0.4*new  (alpha=0.4)    │               │  ┃
┃ │ │ accFiltered[i]  = 0.9*old + 0.1*new  (alpha=0.1)    │               │  ┃
┃ │ │                                                       │               │  ┃
┃ │ │ Mục đích: Loại bỏ nhiễu từ rung động cơ             │               │  ┃
┃ │ │ Kỹ thuật: Exponential Moving Average (EMA)          │               │  ┃
┃ │ └──────────────────────────────────────────────────────┘               │  ┃
┃ │ Đầu ra: gyroFiltered[3], accFiltered[3] (float, 32-bit)                │  ┃
┃ │ Tần số: 250Hz | Độ trễ: ~5ms (chấp nhận được)                         │  ┃
┃ │ Ưu điểm: Dữ liệu sạch, sẵn sàng cho AHRS                              │  ┃
┃ └────────────────────────────────────────────────────────────────────────┘  ┃
┗━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━┛
                                      ↓
              (gyroFiltered[], accFiltered[], mag[] - Local)
                                      ↓
┏━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━┓
┃ ┌────────────────────────────────────────────────────────────────────────┐  ┃
┃ │ KHỐI 4: PID FLIGHT CONTROL - CASCADE (Task_Angel, 250Hz)               │  ┃
┃ ├────────────────────────────────────────────────────────────────────────┤  ┃
┃ │ Đầu vào: angle.roll/pitch/yaw, rc_pwm_values[1-3], gyroFiltered[]      │  ┃
┃ │                                                                         │  ┃
┃ │ ╔═══════════════════════════════════════════════════════════════════╗  │  ┃
┃ │ ║ ROLL, PITCH, YAW - Cascade PID (2-Vòng Lặp)                     ║  │  ┃
┃ │ ╠═══════════════════════════════════════════════════════════════════╣  │  ┃
┃ │ ║                                                                   ║  │  ┃
┃ │ ║ ┌─────────────────────┐  ┌─────────────────────────────────┐    ║  │  ┃
┃ │ ║ │ VÒNG NGOÀI (Outer)  │──│ VÒNG TRONG (Inner)              │    ║  │  ┃
┃ │ ║ │ Mục: Góc (Angle)    │  │ Mục: Tốc độ góc (Rate)          │    ║  │  ┃
┃ │ ║ ├─────────────────────┤  ├─────────────────────────────────┤    ║  │  ┃
┃ │ ║ │ Setpoint:           │  │ Setpoint:                       │    ║  │  ┃
┃ │ ║ │ exp_roll (từ RC)    │  │ rate_sp = Kp*angle_error        │    ║  │  ┃
┃ │ ║ │                     │  │                                 │    ║  │  ┃
┃ │ ║ │ Feedback:           │  │ Feedback:                       │    ║  │  ┃
┃ │ ║ │ angle.roll (AHRS)   │  │ gyroFiltered[0] (từ IMU)        │    ║  │  ┃
┃ │ ║ │                     │  │                                 │    ║  │  ┃
┃ │ ║ │ PID: Kp=0.0f        │  │ PID: Kp=2.4f                    │    ║  │  ┃
┃ │ ║ │      Ki=0.0f        │  │      Ki=0.0f / 1.0f             │    ║  │  ┃
┃ │ ║ │      Kd=0.0f        │  │      Kd=0.003f                  │    ║  │  ┃
┃ │ ║ │                     │  │                                 │    ║  │  ┃
┃ │ ║ │ Output:             │  │ Output:                         │    ║  │  ┃
┃ │ ║ │ rate_setpoint       │──│ pidRoll (bù trình)              │    ║  │  ┃
┃ │ ║ │ (-180 đến +180°/s)  │  │ (-500 đến +500)                 │    ║  │  ┃
┃ │ ║ │                     │  │                                 │    ║  │  ┃
┃ │ ║ └─────────────────────┘  └─────────────────────────────────┘    ║  │  ┃
┃ │ ║                                                                   ║  │  ┃
┃ │ ║ Công thức Vòng Ngoài:                                            ║  │  ┃
┃ │ ║   error_angle = expRoll - angle.roll                            ║  │  ┃
┃ │ ║   rate_sp = Kp_outer * error_angle                              ║  │  ┃
┃ │ ║                                                                   ║  │  ┃
┃ │ ║ Công thức Vòng Trong:                                            ║  │  ┃
┃ │ ║   error_rate = rate_sp - gyroFiltered[0]                        ║  │  ┃
┃ │ ║   pidRoll = Kp*error + Ki*integral(error) + Kd*d(error)/dt      ║  │  ┃
┃ │ ║                                                                   ║  │  ┃
┃ │ ║ Tương tự cho PITCH & YAW                                         ║  │  ┃
┃ │ ║                                                                   ║  │  ┃
┃ │ ╚═══════════════════════════════════════════════════════════════════╝  │  ┃
┃ │ Đầu ra: pidRoll, pidPitch, pidYaw (float, ±500)                      │  ┃
┃ │ Tần số: 250Hz | Giới hạn: AntiWindup, Deadband                       │  ┃
┃ │ Ưu điểm: Cascade control ổn định, phản ứng nhanh, chống dao động     │  ┃
┃ └────────────────────────────────────────────────────────────────────────┘  ┃
┗━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━┛
                                      ↓
                  (pidRoll, pidPitch, pidYaw - Local)
                                      ↓
┏━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━┓
┃ ┌────────────────────────────────────────────────────────────────────────┐  ┃
┃ │ KHỐI 5: MOTOR MIXER - QUAD-X CONFIGURATION (Task_Angel, 250Hz)        │  ┃
┃ ├────────────────────────────────────────────────────────────────────────┤  ┃
┃ │ Đầu vào: pidRoll, pidPitch, pidYaw (từ PID)                            │  ┃
┃ │           throttle = rc_pwm_values[2] (từ RC)                          │  ┃
┃ │                                                                         │  ┃
┃ │ ┌──────────────────────────────────────────────────────────┐           │  ┃
┃ │ │           TRƯỚC (FRONT - Mũi Máy Bay)                   │           │  ┃
┃ │ │                                                          │           │  ┃
┃ │ │    Motor_FL (CW)        Motor_FR (CCW)                  │           │  ┃
┃ │ │    (Trước-Trái)         (Trước-Phải)                    │           │  ┃
┃ │ │           \                    /                         │           │  ┃
┃ │ │            \                  /                          │           │  ┃
┃ │ │             \   ┌──────────┐ /                           │           │  ┃
┃ │ │              ── │ STM32F401│──                           │           │  ┃
┃ │ │             /   │  F401    │  \                          │           │  ┃
┃ │ │            /    └──────────┘    \                        │           │  ┃
┃ │ │           /                      \                       │           │  ┃
┃ │ │    Motor_RL (CCW)       Motor_RR (CW)                   │           │  ┃
┃ │ │    (Sau-Trái)           (Sau-Phải)                      │           │  ┃
┃ │ │                                                          │           │  ┃
┃ │ │              SAU (REAR - Đuôi Máy Bay)                  │           │  ┃
┃ │ └──────────────────────────────────────────────────────────┘           │  ┃
┃ │                                                                         │  ┃
┃ │ Công thức Mixing (Quad-X):                                             │  ┃
┃ │ ┌──────────────────────────────────────────────────────┐               │  ┃
┃ │ │ motor_fr = throttle + pidRoll - pidPitch - pidYaw    │               │  ┃
┃ │ │ motor_rr = throttle - pidRoll - pidPitch + pidYaw    │               │  ┃
┃ │ │ motor_rl = throttle - pidRoll + pidPitch - pidYaw    │               │  ┃
┃ │ │ motor_fl = throttle + pidRoll + pidPitch + pidYaw    │               │  ┃
┃ │ └──────────────────────────────────────────────────────┘               │  ┃
┃ │                                                                         │  ┃
┃ │ Giới hạn Saturation:                                                   │  ┃
┃ │ ┌──────────────────────────────────────────────────────┐               │  ┃
┃ │ │ if motor > 2000: motor = 2000  (Lực tối đa)          │               │  ┃
┃ │ │ if motor < 1000: motor = 1000  (Không chạy)          │               │  ┃
┃ │ │ Dải hoạt động: [1000, 2000] microseconds             │               │  ┃
┃ │ └──────────────────────────────────────────────────────┘               │  ┃
┃ │ Đầu ra: motor_fr, motor_rr, motor_rl, motor_fl (float, 1000-2000)     │  ┃
┃ │ Tần số: 250Hz | Ưu điểm: Khử coupling, ổn định Quad-X                │  ┃
┃ └────────────────────────────────────────────────────────────────────────┘  ┃
┗━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━┛
                                      ↓
                (motor_fr, motor_rr, motor_rl, motor_fl)
                                      ↓
┏━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━┓
┃ ┌────────────────────────────────────────────────────────────────────────┐  ┃
┃ │ KHỐI 6: PWM OUTPUT / ESC CONTROL (Task_Angel, 50Hz)                    │  ┃
┃ ├────────────────────────────────────────────────────────────────────────┤  ┃
┃ │ Đầu vào: motor_fr, motor_rr, motor_rl, motor_fl (1000-2000µs)          │  ┃
┃ │                                                                         │  ┃
┃ │ Timer TIM3 Configuration (PWM Mode 1, Freq=50Hz):                      │  ┃
┃ │ ┌─────────────────────────────────────────────────────┐                │  ┃
┃ │ │ Channel 1 (PA6)  ──→ Motor_FR (Front-Right)        │                │  ┃
┃ │ │ Channel 2 (PA7)  ──→ Motor_RR (Rear-Right)         │                │  ┃
┃ │ │ Channel 3 (PB0)  ──→ Motor_RL (Rear-Left)          │                │  ┃
┃ │ │ Channel 4 (PB1)  ──→ Motor_FL (Front-Left)         │                │  ┃
┃ │ │                                                     │                │  ┃
┃ │ │ Nạp giá trị vào CCR (Compare/Capture Register):    │                │  ┃
┃ │ │ __HAL_TIM_SET_COMPARE(&htim3, TIM_CHANNEL_1,       │                │  ┃
┃ │ │                       (uint32_t)motor_fr);          │                │  ┃
┃ │ └─────────────────────────────────────────────────────┘                │  ┃
┃ │                                                                         │  ┃
┃ │ Fail-Safe: Nếu không cập nhật 20ms → PWM lock ở 1000µs                │  ┃
┃ │                                                                         │  ┃
┃ │ Tín hiệu ESC:                                                           │  ┃
┃ │ ┌──────────────────────────────────────┐                               │  ┃
┃ │ │ 1000µs  ──→ Motor STOP (0%)           │                               │  ┃
┃ │ │ 1500µs  ──→ Motor 50% (Medium)        │                               │  ┃
┃ │ │ 2000µs  ──→ Motor FULL (100%)         │                               │  ┃
┃ │ │ PWM Freq = 50Hz (20ms period)         │                               │  ┃
┃ │ └──────────────────────────────────────┘                               │  ┃
┃ │                                                                         │  ┃
┃ │ Đầu ra: 4 xung PWM 50Hz → ESC → Động cơ                               │  ┃
┃ │ Tần số: 50Hz | Ưu điểm: Độc lập Timer, không ảnh hưởng PID           │  ┃
┃ └────────────────────────────────────────────────────────────────────────┘  ┃
┗━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━┛
                                      ↓
                          (PWM Signal 50Hz)
                                      ↓
                        ┌─────────────────────────┐
                        │    4 × ESC (Electronic  │
                        │    Speed Controller)    │
                        │                         │
                        │  ┌─────┐  ┌─────┐      │
                        │  │ FR  │  │ RR  │      │
                        │  └─────┘  └─────┘      │
                        │  ┌─────┐  ┌─────┐      │
                        │  │ RL  │  │ FL  │      │
                        │  └─────┘  └─────┘      │
                        │                         │
                        │  ┌─────┐  ┌─────┐      │
                        │  │ CW  │  │ CCW │      │
                        │  └─────┘  └─────┘      │
                        │                         │
                        └─────────────────────────┘
                                      ↓
                    4 × Brushless Motors Rotation
                    FR(CW) RR(CCW) RL(CW) FL(CCW)

┏━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━┓
┃ ┌────────────────────────────────────────────────────────────────────────┐  ┃
┃ │ KHỐI 7: RTOS KERNEL & IPC (uC/OS-III - Nền tảng cho tất cả)            │  ┃
┃ ├────────────────────────────────────────────────────────────────────────┤  ┃
┃ │                                                                         │  ┃
┃ │ 6 Tasks được quản lý theo Preemptive Priority Scheduling:              │  ┃
┃ │ ┌──────────────────────────────────────────────────────┐               │  ┃
┃ │ │ Priority 10: Task_Startup (Chạy 1 lần, sau delete)  │               │  ┃
┃ │ │ Priority 11: Task_Sensor  (Cao nhất, 250Hz)         │               │  ┃
┃ │ │ Priority 12: Task_Angel   (Cao, 250Hz)              │               │  ┃
┃ │ │ Priority 13: Task_Telemetry (Trung, 1Hz)            │               │  ┃
┃ │ │ Priority 14: Task_Router  (Thấp, Event-driven)      │               │  ┃
┃ │ │ Priority 15: Task_Monitor (Thấp nhất, 1Hz)          │               │  ┃
┃ │ └──────────────────────────────────────────────────────┘               │  ┃
┃ │                                                                         │  ┃
┃ │ 5 Synchronization Objects:                                             │  ┃
┃ │ ┌──────────────────────────────────────────────────────┐               │  ┃
┃ │ │ 1. OS_MUTEX IICMutex                                │               │  ┃
┃ │ │    └─ Bảo vệ I2C1 Bus (Priority Inheritance)        │               │  ┃
┃ │ │                                                      │               │  ┃
┃ │ │ 2. OS_Q SensorData_Q (5 msgs)                       │               │  ┃
┃ │ │    └─ Producer-Consumer: Sensor → Angel             │               │  ┃
┃ │ │                                                      │               │  ┃
┃ │ │ 3. OS_Q Router_Q (30 chars)                         │               │  ┃
┃ │ │    └─ ISR to Task: UART → Router                    │               │  ┃
┃ │ │                                                      │               │  ┃
┃ │ │ 4. OS_FLAG_GRP g_FlightReadinessFlags               │               │  ┃
┃ │ │    └─ Event signaling: Calibration done → Arm ok    │               │  ┃
┃ │ │                                                      │               │  ┃
┃ │ │ 5. CPU_CRITICAL Section                            │               │  ┃
┃ │ │    └─ Atomic PID gains update (Disable interrupt)   │               │  ┃
┃ │ └──────────────────────────────────────────────────────┘               │  ┃
┃ │                                                                         │  ┃
┃ │ Scheduling Algorithm: Preemptive Priority-based                        │  ┃
┃ │ - Task cao ưu tiên luôn chạy trước nếu sẵn sàng                        │  ┃
┃ │ - ISR preempt tất cả task                                              │  ┃
┃ │ - Quantum không dùng (mỗi task chạy cho đến khi block/yield)          │  ┃
┃ │                                                                         │  ┃
┃ │ CPU Tickrate: 84MHz / TICK_RATE (1kHz) = 84000 cycles/tick             │  ┃
┃ │ Context Switch Time: ~5µs (rất nhanh)                                  │  ┃
┃ │                                                                         │  ┃
┃ │ Ưu điểm: Đảm bảo timing critical tasks (Sensor, Angel) luôn cấp độ    │  ┃
┃ │          cao nhất, không bị cản trở bởi task thấp ưu tiên              │  ┃
┃ └────────────────────────────────────────────────────────────────────────┘  ┃
┗━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━┛

═══════════════════════════════════════════════════════════════════════════════

                         DATA FLOW TIMELINE (1 Cycle @ 250Hz)

  RC Receiver          I2C Sensor           DSP & Filter        PID Control
  (50Hz, async)        (Task_Sensor)        (Task_Angel)        (Task_Angel)
       │                    │                    │                   │
       ├─ PWM Input ───────┤                    │                   │
       │                    │                    │                   │
   ISR TIM1/2              ISR @ 4ms             │                   │
   (Edge detect)           │ └─ Mutex Lock      │                   │
       │                    │    │ Đọc I2C      │                   │
       │                    │    │ Mutex Unlock │                   │
       │                    │    │ OSQPost ─────┼──→ OSQPend         │
       │                    │                    │    │              │
       │              Task_Sensor Complete      │    │              │
       │              (T=1.8ms)                  │    │              │
       │                                         │    │ Calibration  │
       │                                         │    │ LPF Filter   │
       │                                         │    │ AHRS         │
       │◄────────── rc_pwm_values[] (volatile) ──┼────┼──────────────┤
       │                                         │    │    │         │
       │                                         │    │    │ PID     │
       │                                         │    │    │ Motor   │
       │                                         │    │    │ Mixing  │
       │                                         │    │    │ PWM Out │
       │                                         │    └────┴─────────┤
       │                                         │                   │
       │                                         │         Task_Angel Complete
       │                                         │         (T=3.95ms)
       │                                         │         │
       │                                         │    ┌─────┴─→ TIM3 PWM Output
       │                                         │    │         │
       │                                    (Sleep)  │      ESC Motor
       │                                  (4ms wait) │      Rotation
       │                                             │
      ────────────────────────────────────────────────────────────────

═══════════════════════════════════════════════════════════════════════════════
```

---

## 8. CÁC CƠ CHẾ ĐỒNG BỘ HÓA & IPC CHI TIẾT

### 8.1 Danh sách Synchronization Objects

**1. OS_MUTEX IICMutex** (Priority Inheritance)
   - **Bảo vệ**: I2C1 Bus (400kHz)
   - **Sử dụng bởi**: Task_Sensor (Prio 11), Task_Telemetry (Prio 13)
   - **Lý do**: Tránh xung đột I2C, chống Priority Inversion
   - **Kỹ thuật**: Priority Inheritance (nhiệm vụ thấp ưu tiên bị nâng lên)

**2. OS_Q SensorData_Q** (Producer-Consumer Queue)
   - **Dung lượng**: 5 bản tin
   - **Kiểu dữ liệu**: struct SensorData_t { int16_t Acel[3], Gyro[3], Mag[3] }
   - **Sử dụng bởi**: Task_Sensor (OSQPost) → Task_Angel (OSQPend)
   - **Đặc tính**: Task_Angel sleep khi không có dữ liệu, tỉnh dậy tức thì
   - **Timeout**: 20ms (FAIL-SAFE: cắt ga nếu mất cảm biến)

**3. OS_Q Router_Q** (ISR to Task Queue)
   - **Dung lượng**: 30 ký tự
   - **Kiểu dữ liệu**: char* (chuỗi lệnh JSON từ UART2)
   - **Sử dụng bởi**: UART2_IRQHandler (OSQPost) → Task_Router (OSQPend)
   - **Ưu điểm**: Tách ISR (nhanh) từ xử lý (chậm), không chặn ngắt khác

**4. OS_FLAG_GRP g_FlightReadinessFlags** (Event Flags)
   - **Cờ**: FLIGHT_FLAG_IMU_CALIBRATED
   - **Lên cờ bởi**: PrepareData() sau ~200 mẫu hiệu chuẩn
   - **Sử dụng bởi**: Các task chờ cờ trước khi cho phép Arming
   - **An toàn**: Không thể bay trước khi cảm biến sẵn sàng

**5. CPU_CRITICAL Section**
   - **Khi sử dụng**: Ghi hệ số PID từ Task_Router
   - **Cơ chế**: Tắt ngắt (Disable) → ghi PID → Bật lại
   - **Lý do**: PID là float (4 byte), ghi mất nhiều chu kỳ CPU
   - **Ưu điểm**: Đảm bảo ghi nguyên tử (Atomic write)

**6. Shared Variable (Không bảo vệ)**
   - **Biến**: volatile uint16_t rc_pwm_values[7]
   - **Cập nhật bởi**: TIM1/TIM2 ISR (50Hz)
   - **Đọc bởi**: Task_Angel, Task_Router
   - **Lý do không dùng Mutex**: Tần số thấp (50Hz), dữ liệu nhỏ (16-bit)
   - **Tối ưu**: Overhead Mutex lớn hơn lợi ích

### 8.2 Luồng dữ liệu trong 1 chu kỳ điều khiển (250Hz = 4ms)

```
T=0ms:    Task_Angel block tại OSQPend(SensorData_Q)
T=0ms:    Task_Sensor thức dậy (4ms periodic)
T=0.1ms:  Task_Sensor lấy Mutex I2C
T=1.2ms:  Task_Sensor đọc xong I2C, đóng gói dữ liệu
T=1.8ms:  Task_Sensor OSQPost(SensorData_Q) 
          → Task_Angel tỉnh dậy ngay (Preempt)
T=1.9ms:  Task_Angel copy dữ liệu, chạy hiệu chuẩn
T=2.0ms:  Task_Angel lọc LPF, chạy AHRS
T=2.6ms:  Task_Angel đọc RC Signal (rc_pwm_values[])
T=2.8ms:  Task_Angel tính toán PID (2 vòng)
T=3.5ms:  Task_Angel trộn kênh động cơ (Motor Mixer)
T=3.8ms:  Task_Angel kiểm tra Arming
T=3.95ms: Task_Angel nạp CCR vào TIM3 (PWM Output)
T=4.0ms:  Task_Angel gọi OSTimeDly(4) → ngủ
T=4.0ms-: CPU cho Task_Router, Task_Telemetry, Task_Monitor
```

### 8.3 Các tình huống tranh chấp (Race Conditions) và cách xử lý

| Tình Huống | Vấn Đề | Giải Pháp |
|---|---|---|
| Task_Sensor & Task_Telemetry cùng I2C | Xung đột bus I2C → dữ liệu rác | Mutex + Priority Inheritance |
| ISR UART & Task_Router cùng đọc buffer | Dữ liệu byte bị mất hoặc xé rách | Queue (ISR Post, Task Pend) |
| Task_Router & Task_Angel cùng đọc PID | PID bị update giữa chừng → lỗi | CPU_CRITICAL Section |
| Task_Angel timeout 20ms → mất cảm biến | Không có dữ liệu → kéo ga bừa bãi | Fail-safe: cắt ga (1000µs) |
| RC giá trị 50Hz, PID 250Hz | Mất đồng bộ | Đọc rc_pwm_values[] không Mutex (ok, dữ liệu nhỏ) |

### 8.4 Priority & Scheduling

```
Độ ưu tiên (từ cao → thấp):
┌────────────────────────────────┐
│ OS_PRIO = 10 (Startup) [Chạy 1 lần rồi delete] │
│ OS_PRIO = 11 (Sensor) [Cao nhất] 250Hz          │
│ OS_PRIO = 12 (Angel)  [Cao] 250Hz               │
│ OS_PRIO = 13 (Telemetry) [Trung bình] 1Hz      │
│ OS_PRIO = 14 (Router) [Thấp] Event-driven      │
│ OS_PRIO = 15 (Monitor) [Thấp nhất] 1Hz         │
└────────────────────────────────┘

Thuật toán Scheduling: Preemptive Priority-based
- Task cao ưu tiên luôn chạy trước nếu sẵn sàng
- Nếu Task cao ngủ/block, CPU cho task mức dưới tiếp theo
- Interrupt (ISR) preempt tất cả task
```

### 8.5 Sơ đồ FSM (Finite State Machine) của hệ thống
GEMINI
```
[STARTUP]
  ├─ Init GPIO, Clock, I2C
  ├─ Init Sensors
  ├─ Init PWM Output
  ├─ Create RTOS Objects
  └─ Create Tasks
      ↓
[CALIBRATION] (200ms)
  ├─ Collect 200 samples
  ├─ Calculate offset & scale
  └─ Set FLIGHT_FLAG_IMU_CALIBRATED
      ↓
[IDLE] (Chờ Arming)
  ├─ Motors = 1000µs (idle)
  ├─ Attitude = OK
  └─ Chờ rc_pwm_values[5] > 1500
      ↓
[ARMED] (Motors Active)
  ├─ Loop 250Hz: Read → AHRS → PID → Mix → PWM
  ├─ Đưa tín hiệu lên động cơ
  └─ Monitor Throttle & Disarm signal
      ├─ If Disarm → [DISARMING]
      └─ If Timeout → [IDLE] (Failsafe)
      ↓
[DISARMING]
  ├─ Giảm dần ga
  ├─ 2 giây chuyển tiếp
  └─ Motors → 1000µs
      ↓
[IDLE]
```

---

## 9. KỸ THUẬT TUNING & DEBUG

### 9.1 Các biến Debug được expose

```c
// Từ app_main.c
extern float web_throttle;
extern float web_expRoll, web_expPitch;
extern uint8_t web_control_en;

// Từ PID.c
extern PID_t rollOuter, rollInner;
extern PID_t pitchOuter, pitchInner;
extern PID_t yawOuter, yawInner;
extern float motor_fr, motor_rr, motor_rl, motor_fl;

// Từ Calibration.c
extern int16_t accCali.Ox, accCali.Oy, accCali.Oz;
extern float accCali.Sx, accCali.Sy, accCali.Sz;
// Tương tự cho gyroCali, magCali
```

### 9.2 Chế độ tuning P Pitch (BROOMSTICK MODE)

```c
#define DEBUG_BROOMSTICK 1  // Bật ở PID.c

// Khóa cứng Roll & Yaw (Kp=0)
// Tune riêng Pitch Inner Loop: Kp từ 0.8f, tăng dần
// Ch5 (3 nấc) để điều chỉnh Kp runtime
// Quan sát: Máy bay không bập bênh, tốc độ phản ứng OK
```

---


---

## 10. MÔ TẢ TỔNG QUAN DỰ ÁN (PROJECT OVERVIEW)

### 10.1 Tên Dự Án & Mục Tiêu

**GEMINI Quadcopter Flight Controller** - Hệ thống điều khiển bay tự động cho máy bay 4 cánh (Quadcopter) dùng STM32F401RET6 microcontroller kết hợp uC/OS-III RTOS.

**Mục tiêu chính:**
- Thiết kế một bộ điều khiển bay (Flight Controller) hoàn chỉnh cho quadcopter F450
- Sử dụng vi điều khiển STM32F401 (Cortex-M4, 84MHz) với hệ điều hành thời gian thực (RTOS) uC/OS-III
- Đạt được tần số điều khiển 250Hz (4ms/chu kỳ) với độ ổn định cao
- Triển khai PID cascade điều khiển góc và tốc độ góc độc lập cho 3 trục (Roll, Pitch, Yaw)
- Tích hợp các cảm biến IMU (MPU6050), La bàn (QMC5883), Khí áp (BMP180) qua I2C
- Nhận tín hiệu điều khiển từ máy thu RC qua 7 kênh PWM
- Xuất tín hiệu điều khiển động cơ ESC qua 4 kênh PWM 50Hz (Quad-X configuration)

### 10.2 Ứng Dụng Thực Tế

Dự án này có thể ứng dụng cho:
- **Quadcopter quân sự/dân sự**: Giám sát, chụp ảnh từ trên cao, khảo sát địa hình
- **Nghiên cứu khoa học**: Phát triển thuật toán điều khiển, AHRS, cảm biến
- **Giáo dục**: Học tập về embedded systems, RTOS, xử lý tín hiệu, điều khiển học
- **Thể thao/Giải trí**: Drone racing, acrobatics

### 10.3 Đặc Điểm Kỹ Thuật Chính
GEMINI
| Thông Số | Chi Tiết |
|---|---|
| **Microcontroller** | STM32F401RET6 (Cortex-M4, 84MHz, 512KB Flash, 96KB SRAM) |
| **RTOS** | uC/OS-III (Preemptive Priority-based Scheduling) |
| **Tần số Điều Khiển** | 250Hz (Chu kỳ 4ms) |
| **Cảm Biến IMU** | MPU6050: Accel + Gyro (6-DoF), 250Hz sampling |
| **Cảm Biến Phụ Trợ** | QMC5883 (La bàn từ), BMP180 (Khí áp/Nhiệt độ) |
| **Giao Tiếp RC Input** | 7 kênh PWM (TIM1, TIM2 - Input Capture) từ máy thu |
| **Giao Tiếp Motor Output** | 4 kênh PWM 50Hz (TIM3) điều khiển 4 ESC |
| **Giao Tiếp Debug** | USART2 115200 baud, hỗ trợ ANO Protocol & JSON |
| **Điều Khiển** | Cascade PID (2 vòng lặp × 3 trục = 6 bộ PID) |
| **IPC Synchronization** | 1 Mutex, 2 Message Queue, 1 Event Flag, Critical Section |
| **Power** | 5V (từ Power Module), 3.3V nội bộ (LDO) |
| **Form Factor** | PCB kích thước 50×50mm, mount trên F450 frame |

### 10.4 Kiến Trúc Phần Mềm Tổng Quan

Phần mềm được chia thành **7 khối chức năng** hoạt động theo mô hình **Producer-Consumer** với RTOS:

1. **Input Layer** (RC PWM capture): Nhận tín hiệu điều khiển từ RC
2. **Sensor Layer** (I2C reading @ 250Hz): Thu thập dữ liệu từ cảm biến
3. **DSP Layer** (Filtering): Tiền xử lý dữ liệu cảm biến
4. **Estimation Layer** (AHRS): Ước tính trạng thái bay (góc, tốc độ)
5. **Control Layer** (Cascade PID @ 250Hz): Điều khiển PID
6. **Mixing Layer** (Quad-X): Trộn tín hiệu động cơ
7. **Output Layer** (PWM @ 50Hz): Xuất tín hiệu điều khiển ESC

### 10.5 Lợi Ích Sử Dụng RTOS (uC/OS-III)

✓ **Concurrency**: Chạy 6 task độc lập đồng thời
✓ **Determinism**: Tần số điều khiển chính xác 250Hz
✓ **Preemption**: Task cao ưu tiên (Sensor @ 250Hz) luôn được CPU
✓ **Synchronization**: Mutex, Queue, Flags tránh race condition
✓ **Priority Inheritance**: Chống Priority Inversion khi dùng Mutex
✓ **Fail-Safe**: Timeout 20ms tự động cắt ga nếu mất cảm biến
✓ **Scalability**: Dễ thêm task mới mà không ảnh hưởng task cũ

---

## 11. CÂU HỎI CHUYÊN SÂU & TRẢ LỜI (DEEP DIVE Q&A)

### Q1: Tại sao chọn tần số điều khiển 250Hz thay vì 500Hz hoặc 100Hz?

**Trả lời:**

250Hz là "điểm vàng" (sweet spot) cho quadcopter:

1. **Độ ổn định**: Đủ nhanh để phản ứng với nhiễu (motor vibration ~120Hz) mà không gây oscillation
2. **Overhead CPU**: Mỗi chu kỳ 4ms, Task_Angel dùng ~3ms xử lý PID/Mixing, còn 1ms cho task khác
3. **Latency**: Trễ điều khiển ~2ms (từ RC input đến PWM output), chấp nhận được
4. **Bandwidth**: Đủ để stabilize roll/pitch (~10rad/s max), nhưng không cần quá cao
5. **IMU Sensor**: MPU6050 native 250Hz sampling, tận dụng tối đa

**Nếu tăng lên 500Hz:**
   - Overhead CPU tăng gấp đôi → có thể không kịp xử lý
   - Lợi ích giảm đi (bandwidth motor giới hạn ~50Hz)
   - Không cần thiết

**Nếu giảm xuống 100Hz:**
   - Phản ứng chậm → drone bập bênh, khó điều khiển
   - Không thể stabilize nhanh chóng

---

### Q2: Tại sao dùng Cascade PID (2 vòng) thay vì Simple PID (1 vòng)?

**Trả lời:**

Cascade PID có 2 vòng lặp độc lập:
- **Vòng ngoài (Outer Loop)**: Angle control (ổn định góc Roll/Pitch/Yaw)
- **Vòng trong (Inner Loop)**: Rate control (điều khiển tốc độ góc)

**Ưu điểm của Cascade PID:**

```
Simple PID (1 vòng):
  Setpoint (góc) → [PID] → Motor output
  ✗ Phản ứng chậm, dễ overshoot
  ✗ Khó tune, Kp/Ki/Kd phụ thuộc vào tải động cơ
  
Cascade PID (2 vòng):
  Setpoint (góc) → [Outer PID] → Rate setpoint
                                      ↓
                     Feedback (gyro) → [Inner PID] → Motor output
  ✓ Phản ứng nhanh, undershoot, precision cao
  ✓ Dễ tune: Outer ổn định góc, Inner ổn định rate
  ✓ Inner loop tự động bù lỗi động cơ, shaft friction
```

**Công thức:**

Vòng ngoài: `rate_sp = Kp_outer * (angle_desired - angle_actual)`

Vòng trong: `motor_output = Kp_inner * (rate_sp - rate_actual) + Ki*integral + Kd*derivative`

**Kỹ lưỡng tune:**
- Đầu tiên tune Kp_inner cho vòng trong (BROOMSTICK MODE)
- Sau tune Kp_outer cho vòng ngoài (Full Mode)

---

### Q3: Tại sao lọc LPF với alpha=0.4 (Gyro) và alpha=0.1 (Accel)?

**Trả lời:**

**Alpha = (1 - LPF_COEFF)** trong công thức: `filtered = (1-alpha)*old + alpha*new`

- Alpha cao (0.4) = Lọc yếu = Phản ứng nhanh nhưng nhiễu lớn
- Alpha thấp (0.1) = Lọc mạnh = Phản ứng chậm nhưng sạch

**Lý do khác nhau:**

```
GYRO (alpha = 0.4f - Lọc Yếu):
  ✓ Cần phản ứng nhanh vì Gyro là đầu vào của Inner Loop
  ✓ Nếu lọc quá mạnh → độ trễ lớn → PID dao động
  ✓ Gyro tự nhiên ít nhiễu (trừ bias offset)
  ✗ Nhưng dễ bị ảnh hưởng rung động cơ

ACCEL (alpha = 0.1f - Lọc Mạnh):
  ✓ Accel dùng cho AHRS (Attitude estimation), không cần phản ứng nhanh
  ✓ Lọc mạnh → Vector trọng lực ổn định → AHRS chính xác
  ✓ Accel dễ bị nhiễu rung động cơ (gấp 10x so với Gyro)
  ✗ Có độ trễ ~20ms, nhưng AHRS không cần tức thì
```

**Công thức LPF Exponential:**
```
gyroFiltered[i] = 0.6 * old_gyro[i] + 0.4 * new_gyro[i]
                = (1.0 - 0.4) * old + 0.4 * new
                
Cắt tần số (Cutoff Freq):
fc = (alpha / 2π) * fs
fc_gyro = (0.4 / 2π) * 250Hz ≈ 15.9Hz
fc_accel = (0.1 / 2π) * 250Hz ≈ 4.0Hz
```

---

### Q4: Tại sao lại cần Mutex bảo vệ I2C1 khi đã có Priority Inheritance?

**Trả lời:**

**Tình huống:**
```
Task_Sensor (Prio 11, HIGH)  ← Đọc I2C 250Hz
Task_Telemetry (Prio 13, LOW) ← Đọc I2C 1Hz

Nếu NO MUTEX:
  T=0ms: Task_Telemetry gọi I2C_read(), gửi START + address
  T=0.2ms: OS context switch sang Task_Sensor (Prio cao)
  T=0.2ms: Task_Sensor cũng gọi I2C_read(), gửi START + address
  
  ✗ I2C bus bị conflict: 2 START condition đồng thời
  ✗ Dữ liệu thứ nhất bị xé rách, thứ hai bị lỗi
  ✗ Bus I2C HANG UP hoặc ERROR
```

**Với Mutex + Priority Inheritance:**
```
T=0ms: Task_Telemetry gọi OSMutexPend(&IICMutex)
       → Mutex granted (không ai giữ)
       → Task_Telemetry dùng I2C (giữ Mutex)

T=0.1ms: Task_Sensor thức dậy, gọi OSMutexPend(&IICMutex)
         → OS thấy Mutex đang giữ bởi Telemetry (Prio 13)
         → OS NÂng Prio của Telemetry lên 11 (= Sensor)
         → Telemetry chạy nhanh hơn để xong việc
         → Task_Sensor tiếp tục chờ

T=0.8ms: Task_Telemetry xong I2C, gọi OSMutexPost()
         → OS trả lại Prio Telemetry = 13
         → OS cấp Mutex cho Task_Sensor

T=0.9ms: Task_Sensor dùng I2C an toàn

✓ Priority Inheritance tránh Priority Inversion
✓ Telemetry không bị Task_Sensor "chen" vào I2C
✓ Không bị deadlock
```

**Kết luận:**
- Mutex đảm bảo **mutual exclusion** (chỉ 1 task dùng I2C cùng lúc)
- Priority Inheritance đảm bảo **không bị đảo ngược độ ưu tiên** (Telemetry ko cản Task_Sensor)
- **Cả hai cần thiết** cho I2C thực tế

---

### Q5: Làm sao để tune PID hệ số Kp, Ki, Kd đúng cách?

**Trả lời:**

**Phương pháp Ziegler-Nichols (Đơn giản) cho Quadcopter:**

**Bước 1: Khóa cứng Roll & Yaw (DEBUG_BROOMSTICK = 1)**
```c
rollOuter.Kp = 0.0f;  // Tắt hoàn toàn
rollInner.Kp = 0.0f;
yawInner.Kp = 0.0f;

// Chỉ giữ Pitch Inner
pitchInner.Kp = ???;  // Sẽ tìm
pitchInner.Ki = 0.0f;
pitchInner.Kd = 0.0f;
```

**Bước 2: Tune Pitch Inner Loop (Kp từ vòng trong)**
- Bắt đầu từ `Kp = 0.5f`
- Tăng dần: 0.5 → 0.8 → 1.2 → 1.5 → 2.0 → ...
- **Dấu hiệu tốt**: Drone phản ứng nhanh nhưng không dao động
- **Dấu hiệu xấu**:
  - Kp quá thấp (< 0.5): Drone chậm phản ứng, lắc lư
  - Kp quá cao (> 3.0): Drone rung lên, dao động nhanh (oscillation)

**Bước 3: Thêm Ki (Loại bỏ steady-state error)**
- Kp đã ổn định ở ~1.0f
- Ki = 0.0f → 0.5f → 1.0f → ...
- **Dấu hiệu**: Drone ổn định góc chính xác hơn, không bị drift

**Bước 4: Thêm Kd (Hãm dao động)**
- Kp=1.0f, Ki=1.0f, Kd=0.0f
- Kd = 0.001f → 0.003f → 0.005f → ...
- **Dấu hiệu**: Dao động giảm, phản ứng mềm mại hơn

**Bước 5: Tune Vòng Ngoài (Outer Loop)**
- Outer Kp bắt đầu từ 1.0f
- Tăng/giảm tuỳ theo phản ứng góc (Roll/Pitch)
- Thường Kp_outer << Kp_inner (ví dụ: 1.0f vs 2.0f)

**Công thức kinh nghiệm F450 + A2212:**
```
Bộ PID khuyến nghị (Broomstick tuning kết thúc):
- Inner Pitch: Kp=1.8f, Ki=1.0f, Kd=0.003f
- Inner Roll:  Kp=2.4f, Ki=0.0f, Kd=0.003f
- Inner Yaw:   Kp=2.0f, Ki=0.5f, Kd=0.001f
- Outer (R/P): Kp=2.5f, Ki=0.0f, Kd=0.0f
```

---

### Q6: Tại sao Quad-X configuration lại cộng/trừ pidYaw khác nhau cho từng động cơ?

**Trả lời:**

**Công thức Quad-X Mixing:**
```
motor_fr = throttle + pidRoll - pidPitch - pidYaw  // Front-Right (CW)
motor_rr = throttle - pidRoll - pidPitch + pidYaw  // Rear-Right (CCW)
motor_rl = throttle - pidRoll + pidPitch - pidYaw  // Rear-Left (CW)
motor_fl = throttle + pidRoll + pidPitch + pidYaw  // Front-Left (CCW)
```

**Lý do:**

Trong cấu hình **Quad-X** (4 động cơ xếp theo hình X):

```
        FRONT
  FL(CCW)    FR(CW)
      \      /
       \    /
        ┌──┐
        │  │
        └──┘
       /    \
      /      \
  RL(CW)    RR(CCW)
        REAR
```

**Khi Yaw (quay):**
- Muốn quay **phải (Yaw+)**: FR & RL (CW) quay nhanh, FL & RR (CCW) quay chậm
- Muốn quay **trái (Yaw-)**: FL & RR (CCW) quay nhanh, FR & RL (CW) quay chậm

```
Yaw+ (Quay phải):
  motor_fr ↑ (+ pidYaw)
  motor_rr ↓ (+ pidYaw)  ← WAIT, CW nên ↑
  motor_rl ↑ (- pidYaw)  ← WRONG
  motor_fl ↓ (+ pidYaw)  ← WRONG

ĐÚNG:
  FR(CW):  + pidYaw    (tăng)
  RR(CCW): + pidYaw    (tăng)  ← Cùng chiều quay, cộng
  RL(CW):  - pidYaw    (giảm)
  FL(CCW): + pidYaw    (tăng)  ← Đối chiều, cộng
```

**Lý do nguyên tắc:**
- **CW motors (FR, RL)** tạo torque quay phải khi tăng speed
- **CCW motors (RR, FL)** tạo torque quay trái khi tăng speed

Để quay phải (+Yaw):
- FR(CW) tăng → torque phải ✓
- RR(CCW) tăng → torque phải ✓
- RL(CW) giảm → torque phải ✓
- FL(CCW) giảm → torque phải ✓

---

### Q7: Tại sao Task_Angel timeout 20ms mà chu kỳ chỉ 4ms (250Hz)?

**Trả lời:**

**Timeout 20ms (không phải 4ms) được thiết kế như fail-safe:**

```
Bình thường (OK):
  T=0ms:    Task_Angel đợi OSQPend(SensorData_Q, timeout=20ms)
  T=1.8ms:  Task_Sensor gửi dữ liệu → OSQPost()
  T=1.9ms:  Task_Angel tỉnh dậy → xử lý
  T=4.0ms:  Task_Angel ngủ lại, chờ dữ liệu tiếp
  T=5.8ms:  Task_Sensor gửi dữ liệu (lần 2)
  ...

Fail-safe (I2C sensor lỗi):
  T=0ms:    Task_Angel đợi OSQPend(SensorData_Q, timeout=20ms)
  T=1.8ms:  Task_Sensor cố gọi I2C nhưng lỗi → không có OSQPost()
  T=4.0ms:  Task_Angel vẫn chờ, không tỉnh dậy
  T=5.8ms:  Task_Sensor lỗi I2C tiếp tục
  ...
  T=20ms:   Timeout!!! OSQPend() trả về OS_ERR_TIMEOUT
  
  Khi đó Task_Angel nên:
  ├─ Ghi log: "Sensor timeout!"
  ├─ Set is_safe_to_fly = 0
  ├─ Cắt ga: motor_* = 1000µs (idle)
  └─ Continue loop (chờ dữ liệu mới hoặc manual disarm)
```

**Lý do chọn 20ms (5 chu kỳ):**
- Nếu timeout = 4ms: Quá ngắn, Task_Sensor chậm 1-2ms là trigger
- 20ms: Cho phép 5 chu kỳ trễ trước fail-safe
- **Trade-off**: An toàn (cắt ga nhanh) vs Stability (không cắt ga vì glitch)

---

### Q8: Message Queue SensorData_Q dùng 5 slot nhưng Task_Angel chỉ cần 1 - tại sao?

**Trả lời:**

**Lý do:**
```
Normal (Synchronized):
  T=0ms:    Task_Angel OSQPend() → Block
  T=1.8ms:  Task_Sensor OSQPost() 1 msg → Q[0] có dữ liệu
  T=1.9ms:  Task_Angel tỉnh dậy, lấy ra Q[0] → empty
  
Nếu Task_Angel chậm (hoặc interrupt):
  T=0ms:    Task_Angel OSQPend() → Block
  T=1.8ms:  Task_Sensor #1 OSQPost() → Q[0]=data1
  T=1.9ms:  Task_Angel chuẩn bị lấy, nhưng:
  T=2.0ms:  ISR UART sang → context switch
  T=3.8ms:  Task_Sensor #2 OSQPost() → Q[1]=data2 (Q có 2 msg!)
  T=4.0ms:  ISR UART xong, Task_Angel tiếp tục
  T=4.1ms:  Task_Angel lấy Q[0]=data1 (BỎ data2!)
  
  ✓ Q có 5 slot → Có thể buffer tới 5 msg
  ✓ Tránh mất dữ liệu nếu Task_Angel chậm 1-2 chu kỳ
  ✓ Ring buffer tự động (Q[4] → Q[0])
```

**Nhưng thực tế:**
- Task_Sensor priority=11 (cao)
- Task_Angel priority=12 (thấp hơn 1)
- → Task_Sensor luôn đánh thức Task_Angel ngay lập tức
- → Q sẽ chỉ dùng 1 slot (99% thời gian)

**Lợi ích 5 slots:**
- Fail-safe nếu Task_Angel bị delay (interrupt khác)
- Không mất dữ liệu
- Ring buffer efficient (O(1) push/pop)

---

### Q9: Tại sao lại dùng volatile uint16_t rc_pwm_values[7] mà không dùng Queue?

**Trả lời:**

**Lý do không dùng Queue cho RC PWM:**

```
OPTION 1: Dùng Queue (ĐỀU XUẤT SAI):
  ┌──────────────────────┐
  │ ISR TIM1/TIM2        │
  │ (50Hz)               │
  │ └─ OSQPost(RC_Q)    │
  │    (16 byte × 7 ch)  │
  └──────────────────────┘
         ↓
    Memory/Queue overhead ~ 100 bytes / message
    Context switch để unblock Task_Angel
    
  ✗ Overhead quá lớn
  ✗ Mỗi 20ms (50Hz) lại gọi OSQPost → CPU tăng
  ✗ Không cần synchronize chặt chẽ
  
OPTION 2: Dùng volatile (ĐÚNG):
  ┌──────────────────────┐
  │ ISR TIM1/TIM2        │
  │ (50Hz)               │
  │ └─ rc_pwm_values[0] │
  │    = pulse_width     │
  └──────────────────────┘
         ↓
    Zero-copy, Atomic operation (16-bit read)
    Task_Angel & Task_Router đọc trực tiếp
    
  ✓ Overhead cực tối thiểu
  ✓ Không cần Queue
  ✓ Synchronous: ISR update → Task đọc ngay
  ✓ volatile: Compiler không optimize cache
```

**Khi nào dùng Queue vs Shared Var:**

| | **Queue** | **Shared Variable (volatile)** |
|---|---|---|
| **Overhead** | Cao (malloc, Q management) | Thấp (truy cập trực tiếp) |
| **Synchronization** | Asynchronous (Block/Unblock) | Synchronous (Real-time) |
| **Lý tưởng cho** | Data lớn, Event-driven | Data nhỏ, High-freq |
| **Ví dụ** | SensorData_Q (250Hz) | rc_pwm_values[] (50Hz) |

**Kết luận:**
- rc_pwm_values[]: 16-bit, 50Hz → volatile đủ
- SensorData_Q: 18 bytes, 250Hz → Queue cần thiết

---

### Q10: Làm sao để debug nếu drone bập bênh hoặc không ổn định?

**Trả lời:**

**Checklist Debug Stability Issues:**

**1. Kiểm tra độ hiệu chuẩn cảm biến (Calibration)**
```c
// In giá trị offset & scale
printf("Accel Offset: %d %d %d\n", accCali.Ox, accCali.Oy, accCali.Oz);
printf("Accel Scale:  %.3f %.3f %.3f\n", accCali.Sx, accCali.Sy, accCali.Sz);

// Phải gần bằng 0/1, nếu lệch lớn → Sensor bị nhiễu hoặc lỗi
```

**2. Kiểm tra angle từ AHRS**
```c
// In angle mỗi 100ms
printf("Roll: %.1f  Pitch: %.1f  Yaw: %.1f\n", 
       angle.roll, angle.pitch, angle.yaw);

// Trước arm: phải ~ 0 độ. Nếu drift → AHRS chọn lệch
```

**3. Kiểm tra PID output**
```c
// In pidRoll, pidPitch, pidYaw
printf("PID: R=%.1f P=%.1f Y=%.1f\n", pidRoll, pidPitch, pidYaw);

// Phải cân bằng (tổng ≈ 0 khi hover). Nếu lệch → Kp/Ki/Kd sai
```

**4. Kiểm tra motor mixing**
```c
// In motor PWM
printf("Motors: FR=%d RR=%d RL=%d FL=%d\n", 
       (int)motor_fr, (int)motor_rr, (int)motor_rl, (int)motor_fl);

// Bình thường hover: ~ 1300-1400µs. Nếu quá cao/thấp → không cân bằng
```

**5. Kiểm tra RC signal**
```c
// In rc_pwm_values
printf("RC: Ch0=%d Ch1=%d Ch2=%d ... Ch6=%d\n", 
       rc_pwm_values[0], rc_pwm_values[1], ...);

// Phải trong [1000, 2000]. Nếu toàn 0 → Receiver lỗi
```

**Các tình huống cơ bản:**

| Triệu Chứng | Nguyên Nhân | Giải Pháp |
|---|---|---|
| Drone lắc lư (wobble) | LPF alpha quá cao | Giảm alpha: 0.4 → 0.3 |
| Drone dao động (oscillation) | Kp quá cao | Giảm Kp: 2.4 → 1.8 |
| Drone chậm phản ứng | Kp quá thấp | Tăng Kp: 0.5 → 1.0 |
| Drift góc (không quay lại 0) | Ki quá thấp hoặc Bias offset | Tăng Ki hoặc hiệu chuẩn lại |
| Motor 1 quay nhanh hơn 3 cái | ESC hoặc động cơ lỗi | Kiểm tra ESC/Motor |
| Cắt ga bất ngờ @ 20ms | I2C timeout (sensor lỗi) | Kiểm tra I2C, Sensor connection |

---

---

## 12. GIẢI THÍCH KIẾN TRÚC DỰ ÁN (BẢN DỄ HIỂU NHẤT)

Nếu các phần kỹ thuật phía trên làm bạn thấy phức tạp, hãy hình dung dự án này giống như một "Cơ thể con người" đang điều khiển máy bay. Hệ điều hành RTOS (uC/OS-III) chính là "Hệ thần kinh trung ương" điều phối mọi thứ.

### 12.1 Ba khối chức năng chính của cơ thể Quadcopter

1. **"Tai và Mắt" (Thu thập thông tin - Khối Input & Sensor):**
   - **Tai (RC Receiver):** Lắng nghe lệnh từ phi công (lên, xuống, trái, phải). STM32 dùng các chân cắm (Hardware Timer: TIM1, TIM2) để "đo" tín hiệu này liên tục.
   - **Mắt (Cảm biến MPU6050):** Nhìn xem máy bay đang nghiêng ngả ra sao trong không gian. Nó được giao tiếp qua chuẩn I2C1.

2. **"Não bộ" (Xử lý và Ra quyết định - Khối DSP & PID):**
   - Não bộ (chính là `Task_Angel`) sẽ lấy thông tin từ "Mắt" (độ nghiêng thực tế) và "Tai" (độ nghiêng phi công muốn).
   - Nếu phi công muốn bay thẳng, nhưng gió thổi làm máy bay nghiêng trái, Não bộ sẽ dùng **Thuật toán PID** để tính ra: "Tôi cần ép động cơ bên trái quay mạnh hơn một chút để cân bằng lại".

3. **"Cơ bắp" (Thực thi - Khối Motor Mixer & PWM Output):**
   - Não bộ truyền lệnh tới 4 động cơ (qua TIM3 - xuất xung PWM). Động cơ sẽ quay nhanh hoặc chậm lại để thực hiện việc cân bằng đó.

### 12.2 Câu chuyện về vòng lặp sinh tử 4ms (Tương tác Task và Task)

Máy bay cần sự thăng bằng tuyệt đối, nên "Não bộ" phải suy nghĩ và ra quyết định **250 lần mỗi giây** (mỗi vòng lặp tốn đúng 4 milli-giây hay 4ms).

Hệ điều hành uC/OS-III chia công việc cho các "Thợ" (Task) và quy định ai quan trọng hơn:
- **Thợ Cảm biến (`Task_Sensor` - Độ ưu tiên cao nhất):** Cứ đúng 4ms là thức dậy, đọc con mắt (MPU6050) cực nhanh. Đọc xong, nó đóng gói dữ liệu ném vào một cái "Hòm thư" (`SensorData_Q` - Message Queue).
- **Thợ Não bộ (`Task_Angel` - Độ ưu tiên cao thứ 2):** Bình thường anh này sẽ **ngủ** để đỡ tốn điện. Ngay khi Thợ Cảm biến ném thư vào hòm, hệ điều hành lập tức **đánh thức** anh Não bộ dậy. Não bộ đọc thư, kết hợp với lệnh từ phi công, tính toán thuật toán PID mất khoảng 2-3ms, sau đó ra lệnh cho Động cơ. Xong việc, anh lại đi ngủ chờ lá thư tiếp theo.

*=> **Bài học rút ra:** Đây là cách Task tương tác với Task qua Hòm thư (Message Queue). Việc này đảm bảo "Não bộ" luôn chạy khớp nhịp 100% với "Mắt".*

### 12.3 Ngắt (ISR) - "Những cuộc gọi khẩn cấp" (Tương tác ISR và Task)

Trong lúc các Thợ đang làm việc, có những sự kiện bên ngoài xảy ra bất thình lình, không báo trước. Đó gọi là Ngắt (Interrupt - ISR). Ngắt phải xử lý **cực kỳ nhanh** rồi thoái lui ngay để không làm treo máy.

**Ví dụ 1: Tương tác Ngắt (ISR) với Task bằng "Ghi chú nhanh" (Biến Volatile)**
- Tín hiệu từ tay điều khiển của phi công bay đến bất cứ lúc nào. Phần cứng kích hoạt ngắt (TIM_ISR).
- **Cách làm:** Ngắt không gọi ai dậy cả. Nó chỉ lẳng lặng lấy bút ghi giá trị ga, hướng bay mới vào một tờ giấy dán trên tường (đó chính là mảng biến toàn cục `volatile rc_pwm_values[]`).
- **Tương tác:** Lần tới khi Thợ Não bộ (`Task_Angel`) thức dậy làm việc, anh ta sẽ liếc nhìn tờ giấy này để biết phi công đang muốn gì. Rất nhanh và không ai phải chờ ai!

**Ví dụ 2: Tương tác Ngắt (ISR) với Task bằng "Hòm thư phụ" (Message Queue)**
- Phi công dùng điện thoại bấm gửi một đoạn cấu hình PID dài ngoằng qua Bluetooth (UART_ISR).
- **Cách làm:** Ngắt RX nhảy ra hứng từng chữ cái một (`A`, `B`, `C`...). Nếu bắt ngắt đứng lại ghép chữ và dịch nghĩa thì sẽ quá lâu, máy bay không được điều khiển sẽ rơi mất!
- **Tương tác:** Vì vậy, ngắt chỉ tóm lấy chữ cái, ném tọt vào một Hòm thư phụ (`Router_Q`) rồi thoát ra ngay lập tức. Một anh thợ rảnh rỗi hơn tên là `Task_Router` (độ ưu tiên thấp) sẽ từ từ nhặt từng chữ trong hòm thư ra để dịch và cập nhật cấu hình.

### 12.4 Tranh chấp đồ đạc (Mutex)

Thỉnh thoảng, hai anh thợ cần dùng chung một công cụ:
- Thợ Cảm biến (`Task_Sensor`) cần đọc MPU6050 qua đường dây I2C.
- Thợ Đo thời tiết (`Task_Telemetry`) cần đọc áp suất BMP180 cũng qua đường dây I2C đó.

Nếu cả 2 giành giật đường dây cùng lúc, tín hiệu sẽ đứt. 
- **Giải quyết:** Hệ điều hành phát cho họ 1 cái chìa khóa phòng I2C tên là `IICMutex`. Ai cầm khóa mới được dùng. Đặc biệt, nếu anh Đo thời tiết (thấp bé) đang cầm khóa mà anh Cảm biến (quan trọng) đang cần gấp, hệ điều hành sẽ "bơm doping" (Priority Inheritance) cho anh Thời tiết làm thật nhanh để còn trả khóa cho anh Cảm biến, tránh làm máy bay bị rơi do lấy cảm biến chậm.

**Tóm lại:**
Nhờ việc chia nhỏ công việc thành các Task, dùng Ngắt (ISR) để bắt các sự kiện nhanh, và dùng Message Queue/Mutex để trao đổi dữ liệu mượt mà; vi điều khiển STM32 dù chỉ có 1 nhân (1 lõi xử lý) nhưng vẫn có thể làm việc như một nhà máy nhịp nhàng, giúp máy bay giữ thăng bằng hoàn hảo trên không trung.




































Dựa vào cấu trúc code trong file MahoneyAHRS.c của dự án, đây là giải thích chi tiết về Input, Output và Tác dụng/Mục đích của thuật toán Mahony:

1. Đầu vào (Input) của MahoneyAHRS.c
Đầu vào chính của thuật toán là dữ liệu thô (hoặc đã qua bước đổi đơn vị cơ bản) từ các cảm biến quán tính (IMU). Chúng được truyền vào thông qua tham số của các hàm MahonyAHRSupdate() (9 trục) hoặc MahonyAHRSupdateIMU() (6 trục):

Từ Con quay hồi chuyển (Gyroscope) - gx, gy, gz: Vận tốc góc xoay quanh 3 trục (X, Y, Z) của máy bay. Yêu cầu đơn vị thường là Radians/second(rad/s).
Từ Gia tốc kế (Accelerometer) - ax, ay, az: Vector lực tác động lên máy bay (chủ yếu đo trọng lực Trái đất g khi bay ổn định). Đơn vị có thể là g,m/s² hoặc giá trị thô, vì ngay đầu thuật toán hệ vector này sẽ được chuẩn hóa (normalize) về độ dài 1.
Từ La bàn điện tử (Magnetometer) - mx, my, mz: (Chỉ dùng trong 9-DOF). Dữ liệu cường độ từ trường quanh 3 trục để xác định hướng Bắc từ. Cũng sẽ được chuẩn hóa ngay trong hàm.
Thời gian trích mẫu (Chu kỳ lặp) - Biến toàn cục deltaT: Thời gian trôi qua giữa 2 lần chạy vòng lặp (Δt). Thuật toán cần biến này để thực hiện phép toán tích phân vận tốc góc thành góc vị trí theo thời gian.
2. Đầu ra (Output) của MahoneyAHRS.c
Sau quá trình tính toán ma trận và góc, file này xuất ra 2 dạng kết quả chính lưu vào các biến toàn cục:

Tứ diệp phân (Quaternion) - q0, q1, q2, q3: Đại diện toán học về tư thế hiện tại của quadcopter trong không gian 3 chiều. Sử dụng Quaternion thay vì góc Euler trong quá trình tính toán giúp thuật toán tránh được hiện tượng kẹt khung các đăng (Gimbal lock).
Góc Euler (Euler Angles) - Cấu trúc angle: Ở cuối hàm, từ q0, q1, q2, q3, code giải mã ngược ra 3 góc dễ hiểu nhất đối với con người để đẩy vào bộ điều khiển vòng lặp PID của Quadcopter:
angle.roll (Góc lăng ngang): Nghiêng trái/phải.
angle.pitch (Góc tây nghiêng): Chúc mũi xuống/Ngóc mũi lên.
angle.yaw (Góc xoay): Xoay đầu bay sang trái/phải xung quanh trục Z.
(Ghi chú: Đơn vị xuất ra đã được nhân với RAD_TO_DEGREE để đổi ra độ °).
3. Tác dụng của Thuật toán Mahony (Mahony AHRS)
Mahony AHRS (Attitude and Heading Reference System) là một thuật toán cực kỳ nổi tiếng trong mảng Drone/Robotics do Robert Mahony tạo ra. Tác dụng chính của nó là "Trộn tín hiệu (Sensor Fusion)" để có được góc nghiêng chính xác tuyệt đối.

Tại sao phải trộn?

Gyroscope (Con quay hồi chuyển): Đo thay đổi góc rất nhanh và cực kỳ chính xác trong thời gian ngắn. Khuyết điểm: Bị trôi dạt (drift) dần theo thời gian. Nếu chỉ dùng Gyro, sau 1 phút máy bay đang nằm yên cũng tưởng là bị lộn ngược.
Accelerometer (Gia tốc kế): Đo được trọng lực Trái đất (vector chỉ thẳng xuống đất), qua đó biết được đâu là phương ngang tuyệt đối. Khuyết điểm: Phản ứng chậm, cực kỳ nhiễu khi động cơ Quadcopter rung hoặc khi máy bay vọt đi (vì nó đo mọi gia tốc, không chỉ trọng lực).
Magnetometer (La bàn): Giúp xác định hướng quay (Yaw). Khuyết điểm: Dễ bị nhiễu bởi dây điện từ ESC, động cơ.
Cách thuật toán Mahony hoạt động (Bộ lọc bù trừ - Complementary Filter bằng bộ PI):

Thuật toán chủ yếu dựa vào Gyroscope để theo dõi chuyển động vì tính chất phản hồi nhanh của nó.
Tuy nhiên, nó liên tục lấy vector trọng lực từ Accelerometer và phương Bắc từ Magnetometer làm "chuẩn" (Reference) để kiểm tra xem Gyro đang bị lệch hướng bao nhiêu (gọi là vector sai số góc halfex, halfey, halfez).
Nó dùng một bộ điều khiển PI (Proportional-Integral) nội bộ để tinh chỉnh lại Gyro:
Hệ số P (twoKp - Proportional): Lực kéo Gyro về lại phương đúng (theo Accel) mạnh hay yếu. Như chú thích trong file, Kp để thấp (0.8) là để nó không phản ứng quá gắt với những nhiễu rung lắc gia tốc nhất thời khi Drone di chuyển.
Hệ số I (twoKi - Integral): Tính tổng dồn các sai số để khử đi các thiên lệch (bias) vật lý cố định của cảm biến Gyro (chống trôi góc). Tăng Ki lên 0.05 giúp nó tự kéo góc về 0 độ một cách triệt để nếu bị trôi.
Ưu điểm tuyệt đối so với các thuật toán khác (như Kalman Filter): Mahony sử dụng các kỹ thuật toán học giảm tải cực kỳ thông minh (như hàm invSqrt tính nhẩm nghịch đảo căn bậc hai trong máy tính thay vì thư viện math.h). Điều này giúp nó chạy rất nhẹ, tốn cực kỳ ít CPU, hoàn toàn có thể chạy tại tần số rất cao (như 250Hz - 500Hz) trên vi điều khiển STM32F4 của bạn để Drone luôn nhận được góc phản hồi mượt mà theo thời gian thực (Real-time).




dau vao 

Bộ PID hoạt động theo nguyên tắc so sánh giữa Mong muốn (Setpoint) và Thực tế (Feedback). Do dự án dùng hệ thống PID 2 vòng (Cascade PID), đầu vào của nó gồm:

A. Đầu vào Mong muốn (Setpoint) từ Người dùng:

RC Receiver (Tay cầm): Đọc từ mảng rc_pwm_values[] (được cập nhật bằng Timer Input Capture) để biết phi công đang muốn ga (Throttle), nghiêng trái/phải (Roll) hay chúi/ngóc (Pitch) bao nhiêu. Tín hiệu này sau đó được chuyển thành biến expMode, expRoll, expPitch.
Hoặc Web Dashboard: Nếu bật chế độ Web (web_control_en == 1), nó sẽ lấy lệnh từ biến web_throttle, web_expRoll, web_expPitch.
B. Đầu vào Thực tế (Feedback) từ Cảm biến:

Vòng ngoài (Angle - Góc nghiêng): Lấy dữ liệu góc thực tế từ biến toàn cục angle (angle.roll, angle.pitch, angle.yaw). Biến này do thuật toán Mahony AHRS xuất ra.
Vòng trong (Rate - Tốc độ góc): Lấy vận tốc quay thực tế từ Gyroscope (đã qua lọc nhiễu) truyền vào qua tham số gyroFiltered[].


=> dau ra :


2. Đầu ra (Output) đi đâu?
Sau khi dùng công thức PID tính toán ra được lượng bù đắp là pidRoll, pidPitch, và pidYaw, thuật toán sẽ trộn chúng lại với nhau (Khối Motor Mixing).

Đầu ra cuối cùng là các lệnh xuất xung PWM truyền xuống ESC (Mạch điều tốc động cơ):

Bước 1 - Motor Mixing: Tính toán tốc độ cho từng động cơ theo hình Quad-X:
motor_fr (Trước-Phải) = Ga - Roll - Pitch - Yaw
motor_rr (Sau-Phải) = Ga - Roll + Pitch + Yaw
motor_rl (Sau-Trái) = Ga + Roll + Pitch - Yaw
motor_fl (Trước-Trái) = Ga + Roll - Pitch + Yaw (Giá trị giới hạn từ 1000 đến 2000 micro-giây).
Bước 2 - Xuất ra phần cứng: Giá trị motor_* được nạp trực tiếp vào các thanh ghi của Timer 3 (htim3) thông qua các lệnh __HAL_TIM_SET_COMPARE.
TIM_CHANNEL_1 -> Chân PA6 (Xuất tín hiệu ra ESC motor Trước-Phải)
TIM_CHANNEL_2 -> Chân PA7 (Xuất tín hiệu ra ESC motor Sau-Phải)
TIM_CHANNEL_3 -> Chân PB0 (Xuất tín hiệu ra ESC motor Sau-Trái)
TIM_CHANNEL_4 -> Chân PB1 (Xuất tín hiệu ra ESC motor Trước-Trái)
Tóm lại: Đầu vào là "Lệnh tay cầm + Góc thực tế do cảm biến đo", đầu ra là "Xung PWM (1000-2000us) chạy thẳng vào thanh ghi Timer 3 để làm quay 4 động cơ trên máy bay".



// cac cau hoi ve thuat toan mahony ahrs

