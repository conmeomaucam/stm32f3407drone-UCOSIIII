#include "app_main.h"
#include "main.h"
#include "i2c.h"
#include "tim.h"
#include "usart.h"
#include "gpio.h"
#include "includes.h"
#include <string.h>
#include <stdlib.h>
#include "../Algorithm/Flash_EEPROM.h" // Thêm module lưu trữ Flash

#define DEBUG_BROOMSTICK 1 // BẬT CHẾ ĐỘ CÁN CHỔI ĐỂ TUNE PITCH

/*============================================================================*/
/*                           GLOBAL VARIABLES                                 */
/*============================================================================*/
// Sensor structs
// Cấu hình chế độ truyền thông trong Task_Com
#define USE_ANO_PROTOCOL 0 // 1: Gửi Data nhị phân cho phần mềm ANO | 0: Gửi JSON Text cho Web Dashboard

// Struct để đóng gói dữ liệu cảm biến thô
typedef struct
{
    int16_t Acel[3];
    int16_t Gyro[3];
    int16_t Mag[3];
} SensorData_t;

QMC_t qmc;

// Raw sensor data
int16_t Acel[3], Gyro[3], Mag[3];

// Calibrated and converted data
float acc[3], gyro[3], mag[3];

// Filtered accelerometer data
float accFiltered[3] = {0.0f};

// Filtered gyroscope data
float gyroFiltered[3] = {0.0f};

// HỆ SỐ BỘ LỌC THÔNG THẤP (LPF)
// Biến toàn cục để có thể tinh chỉnh runtime và lưu vào Flash.
// Giá trị càng cao -> lọc càng yếu, phản ứng càng nhanh.
// PHÂN TÍCH: Giá trị alpha quá thấp (ví dụ 0.15) sẽ lọc rất mạnh nhưng gây ra độ trễ lớn ở tầng phần mềm.
// Độ trễ này cộng với độ trễ của bộ lọc phần cứng sẽ làm cho PID phản ứng chậm, gây ra dao động "lắc lư".
//
// ĐỀ XUẤT: Nới lỏng bộ lọc phần mềm để giảm độ trễ.
// Giá trị 0.4f là một điểm khởi đầu cân bằng tốt, nó vẫn đủ để làm mượt tín hiệu cho khâu D,
// nhưng đủ nhanh để PID hoạt động hiệu quả.
float LPF_ALPHA = 0.4f;

// Estimated angles (Roll, Pitch, Yaw)
Angle angle;

// Environment and control variables
float Height;
float Pressure;
float Temperature;

// Extern motor variables from PID.c
extern float motor_fr, motor_rr, motor_rl, motor_fl;
extern void Send_EulerBUFF(void);
extern void ANO_Send_Motor_Speed(uint16_t m1, uint16_t m2, uint16_t m3, uint16_t m4);
extern void Send_IMUBUFF(void);
extern void Send_MotionCal_Data(void);

// --- EXTERNS CHO PID TUNING ---
extern char rx_buffer[];
extern uint8_t rx_data_ready;
#include "PID.h"
extern PID_t rollOuter, rollInner;
extern PID_t pitchOuter, pitchInner;
extern PID_t yawOuter, yawInner;
extern float web_throttle;
extern float web_expRoll;
extern float web_expPitch;
extern uint8_t web_control_en;
extern uint8_t web_autotune_en;

/*------------------- RTOS VARIABLES -------------------*/
OS_TCB TaskStartupTCB;
OS_TCB TaskAngelTCB;
OS_TCB TaskTelemetryTCB;
OS_TCB TaskRouterTCB;
OS_TCB TaskSensorTCB; // Task mới chuyên đọc cảm biến
OS_TCB TaskMonitorTCB;

CPU_STK TaskStartupStk[1024]; // TĂNG STACK: Tăng gấp đôi stack cho Task Startup để tránh bị tràn
CPU_STK TaskAngelStk[1024];
CPU_STK TaskTelemetryStk[512];
CPU_STK TaskRouterStk[512];
CPU_STK TaskSensorStk[512]; // Stack cho Task cảm biến
CPU_STK TaskMonitorStk[512];

// Pool dữ liệu để truyền qua Queue an toàn
static SensorData_t sensor_pool[5];
static uint8_t pool_ptr = 0;

/* Message Queue cho Router */
OS_Q Router_Q;

// Message Queue để TaskSensor gửi dữ liệu cho TaskAngel
OS_Q SensorData_Q;

// Định nghĩa các đối tượng RTOS toàn cục
OS_MUTEX IICMutex;                  // Mutex để bảo vệ bus I2C (được khai báo extern trong MPU6050.c)
OS_FLAG_GRP g_FlightReadinessFlags; // Nhóm cờ trạng thái bay (được khai báo extern trong Calibration.c)

// Biến đếm tần số cho các task
volatile uint32_t g_sensor_loop_hz = 0;
volatile uint32_t g_angel_loop_hz = 0;

// Biến lưu thời gian thực thi của các task quan trọng (đơn vị: micro-giây)
volatile uint32_t g_sensor_exec_us = 0;
volatile uint32_t g_angel_exec_us = 0;

/*============================================================================*/
/* FUNCTION PROTOTYPES                                                        */
/*============================================================================*/
void Task_Startup(void *p_arg);
void Task_Angel(void *p_arg);
void Task_Telemetry(void *p_arg);
void Task_Router(void *p_arg);
void Task_Sensor(void *p_arg); // Prototype cho Task mới
void Task_Monitor(void *p_arg);
static void PrintTaskStatus(OS_TCB *p_tcb, const char *p_name);

int _write(int file, char *ptr, int len)
{
    HAL_UART_Transmit(&huart2, (uint8_t *)ptr, len, HAL_MAX_DELAY);
    return len;
}
extern void SystemClock_Config(void);
/*============================================================================*/
/* RTOS CONFIG                                                                */
/*============================================================================*/
#define TASK_STARTUP_PRIO 10
#define TASK_SENSOR_PRIO 11 // Ưu tiên cao, đảm bảo dữ liệu sẵn sàng
#define TASK_ANGEL_PRIO 12  // Ưu tiên thấp hơn TaskSensor
#define TASK_TELEMETRY_PRIO 13
#define TASK_ROUTER_PRIO 14
#define TASK_MONITOR_PRIO 15 // Độ ưu tiên thấp nhất

/**
 * @brief Application entry point.
 */
void app_main(void)
{
    OS_ERR err;

    SystemCoreClockUpdate();
    OS_CPU_SysTickInit(SystemCoreClock / OS_CFG_TICK_RATE_HZ);

    // Khởi tạo uC/OS-III. Hàm này sẽ cấu hình các cấu trúc dữ liệu nội bộ của HĐH.
    OSInit(&err);
    if (err != OS_ERR_NONE)
    {
        // Lỗi nghiêm trọng, HĐH không thể khởi tạo. Treo ở đây.
        while (1)
            ;
    }

    // Tạo Task khởi động (Startup Task). Task này sẽ chạy đầu tiên.
    OSTaskCreate((OS_TCB *)&TaskStartupTCB,
                 (CPU_CHAR *)"Task Startup",
                 (OS_TASK_PTR)Task_Startup,
                 (void *)0,
                 (OS_PRIO)TASK_STARTUP_PRIO,
                 (CPU_STK *)&TaskStartupStk[0],
                 (CPU_STK_SIZE)102,  // CẬP NHẬT WATERMARK: 10% của 1024
                 (CPU_STK_SIZE)1024, // CẬP NHẬT STACK SIZE: Tổng kích thước stack mới
                 (OS_MSG_QTY)0,
                 (OS_TICK)0,
                 (void *)0,
                 (OS_OPT)(OS_OPT_TASK_STK_CHK | OS_OPT_TASK_STK_CLR),
                 (OS_ERR *)&err);

    if (err != OS_ERR_NONE)
    {
        while (1)
            ;
    }

    OSStart(&err);
}

/**
 * @brief Startup Task: Runs once to initialize everything.
 */
void Task_Startup(void *p_arg)
{
    OS_ERR err;
    (void)p_arg;

    printf("\r\n--- QUADCOPTER STARTUP BEGIN ---\r\n");
    printf("[1] Initializing Sensors...\r\n");
    MPU6050_Init();
    printf("    -> MPU6050 Initialized.\r\n");

    if (QMC_init(&qmc, &hi2c1, 200) == QMC_OK)
    {
        printf("    -> QMC5883 Initialized.\r\n");
    }
    else
    {
        printf("    -> QMC5883 FAILED TO INITIALIZE.\r\n");
    }

    if (BMP180_Init(&hi2c1) == 0)
    {
        printf("    -> BMP180 Initialized.\r\n");
    }
    else
    {
        printf("    -> BMP180 FAILED TO INITIALIZE.\r\n");
    }

    printf("[2] Initializing Actuators and RC...\r\n");
    PWM_Init();
    RC_PWM_Init();

    printf("[3] Loading parameters from Flash...\r\n");
    float loaded_val;
    // Đọc giá trị LPF_ALPHA từ Flash. Kiểm tra xem nó có hợp lệ không (không phải 0xFFFFFFFF và trong dải an toàn).
    if (Flash_EEPROM_Read_Float(ADDR_LPF_ALPHA, &loaded_val) == HAL_OK && loaded_val >= 0.1f && loaded_val <= 0.99f)
    {
        // Nếu hợp lệ, nạp vào biến toàn cục LPF_ALPHA
        // LPF_ALPHA = loaded_val; // Tạm vô hiệu hóa để dùng số gán cứng
        printf("    -> (Ignored) Flash has LPF Alpha: %.3f, but forcing 0.79\r\n", loaded_val);
    }
    else
    {
        // Nếu không hợp lệ (lần đầu chạy hoặc Flash bị lỗi), dùng giá trị mặc định 0.7f.
        printf("    -> No valid LPF Alpha in Flash, using default: %.3f\r\n", LPF_ALPHA);
    }
    // ÉP MẠNH BỘ LỌC GYRO CHO KHUNG F450 (A2212 + Cánh 1045)
    // Tăng lên 0.4 để giảm trễ pha, giảm rung lắc ở tốc độ ga cao
    LPF_ALPHA = 0.4f;

    PID_Init();
    PID_Time_Init(); // Khởi động Timer 5 để đo deltaT

    printf("[4] Starting Arming & Calibration sequence...\r\n");
    Motor_Start();
    Open_Calib();
    printf("    -> Calibration flag is set.\r\n");

    printf("    -> Enabling UART2 RX Interrupt...\r\n");
    __HAL_UART_ENABLE_IT(&huart2, UART_IT_RXNE);

    printf("    -> Creating Router Queue...\r\n");
    OSQCreate(&Router_Q, "Router Queue", 30, &err); // Tăng lên 30 để không rớt lệnh khi kéo Slider trên Web

    printf("    -> Creating Sensor Data Queue...\r\n");
    OSQCreate(&SensorData_Q, "Sensor Data Queue", 5, &err); // Queue có thể chứa 5 bản tin

    printf("    -> Creating I2C Mutex...\r\n");
    OSMutexCreate(&IICMutex, "I2C Mutex", &err);

    printf("    -> Creating Flight Readiness Flags...\r\n");
    OSFlagCreate(&g_FlightReadinessFlags, "Flight Readiness Flags", 0, &err);

    printf("[5] Creating main tasks...\r\n");
    // Cải tiến: Thêm kiểm tra lỗi và log để dễ debug
    OSTaskCreate((OS_TCB *)&TaskSensorTCB, (CPU_CHAR *)"Task Sensor", Task_Sensor, (void *)0, TASK_SENSOR_PRIO, &TaskSensorStk[0], 51, 512, 0, 0, 0, (OS_OPT_TASK_STK_CHK | OS_OPT_TASK_STK_CLR), &err);

    OSTaskCreate((OS_TCB *)&TaskAngelTCB, (CPU_CHAR *)"Task Angel", Task_Angel, (void *)0, TASK_ANGEL_PRIO, &TaskAngelStk[0], 102, 1024, 0, 0, 0, (OS_OPT_TASK_STK_CHK | OS_OPT_TASK_STK_CLR), &err);

    OSTaskCreate((OS_TCB *)&TaskTelemetryTCB, (CPU_CHAR *)"Task Telemetry", Task_Telemetry, (void *)0, TASK_TELEMETRY_PRIO, &TaskTelemetryStk[0], 51, 512, 0, 0, 0, (OS_OPT_TASK_STK_CHK | OS_OPT_TASK_STK_CLR), &err);

    OSTaskCreate((OS_TCB *)&TaskRouterTCB, (CPU_CHAR *)"Task Router", Task_Router, (void *)0, TASK_ROUTER_PRIO, &TaskRouterStk[0], 51, 512, 0, 0, 0, (OS_OPT_TASK_STK_CHK | OS_OPT_TASK_STK_CLR), &err);

    OSTaskCreate((OS_TCB *)&TaskMonitorTCB, (CPU_CHAR *)"Task Monitor", Task_Monitor, (void *)0, TASK_MONITOR_PRIO, &TaskMonitorStk[0], 51, 512, 0, 0, 0, (OS_OPT_TASK_STK_CHK | OS_OPT_TASK_STK_CLR), &err);

    printf("--- STARTUP COMPLETE. DELETING SELF ---\r\n\r\n");
    OSTaskDel((OS_TCB *)0, &err);
}

/**
 * @brief Main flight control and calculation task.
 */
void Task_Angel(void *p_arg)
{
    (void)p_arg;
    OS_ERR err;
    OS_MSG_SIZE msg_size;
    SensorData_t *p_data;

    Get_PID_Time(); // Reset timer deltaT

    while (1)
    {
        // Đợi dữ liệu từ Task_Sensor. Timeout 20ms (Fail-safe)
        p_data = (SensorData_t *)OSQPend(&SensorData_Q, 20, OS_OPT_PEND_BLOCKING, &msg_size, NULL, &err);

        if (err == OS_ERR_TIMEOUT)
        {
            // FAIL-SAFE: Cắt động cơ nếu mất cảm biến quá lâu
            __HAL_TIM_SET_COMPARE(&htim3, TIM_CHANNEL_1, 1000);
            __HAL_TIM_SET_COMPARE(&htim3, TIM_CHANNEL_2, 1000);
            __HAL_TIM_SET_COMPARE(&htim3, TIM_CHANNEL_3, 1000);
            __HAL_TIM_SET_COMPARE(&htim3, TIM_CHANNEL_4, 1000);
            continue; // Bỏ qua phần còn lại của vòng lặp
        }
        else if (err != OS_ERR_NONE)
        {
            continue; // Các lỗi khác, bỏ qua chu kỳ này
        }

        // 2. Tính deltaT ngay sau khi được đánh thức
        deltaT = Get_PID_Time();

        // 3. Copy dữ liệu nhận được vào các biến toàn cục để các hàm khác sử dụng
        memcpy(Acel, p_data->Acel, sizeof(Acel));
        memcpy(Gyro, p_data->Gyro, sizeof(Gyro));
        memcpy(Mag, p_data->Mag, sizeof(Mag));

        // 4. Chạy hiệu chỉnh (nếu cần)
        PrepareData();

        // 5. Chỉ thực hiện tính toán sau khi hiệu chỉnh xong
        if (Calib_Status() == 0)
        {
            // 4.1. Convert raw data to physical units, applying calibration offsets
            acc[0] = (float)(Acel[0] - accCali.Ox) * accCali.Sx / 16384.0f;
            acc[1] = (float)(Acel[1] - accCali.Oy) * accCali.Sy / 16384.0f;
            acc[2] = (float)(Acel[2] - accCali.Oz) * accCali.Sz / 16384.0f;

            const float gyro_rad_s = (3.14159265f / 180.0f) / 16.4f;
            gyro[0] = (float)(Gyro[0] - gyroCali.Ox) * gyro_rad_s;
            gyro[1] = (float)(Gyro[1] - gyroCali.Oy) * gyro_rad_s;
            gyro[2] = (float)(Gyro[2] - gyroCali.Oz) * gyro_rad_s;

            mag[0] = (float)(Mag[0] - magCali.Ox) * magCali.Sx;
            mag[1] = (float)(Mag[1] - magCali.Oy) * magCali.Sy;
            mag[2] = (float)(Mag[2] - magCali.Oz) * magCali.Sz;

            // 4.2. Filter Gyro and Accel Data using a Low-Pass Filter (LPF)
            // This is CRITICAL to reject motor vibrations.

            // Tách riêng hệ số lọc cho Gia tốc kế (Accel).
            // Bộ lọc này có thể để rất mạnh (alpha thấp) vì việc ổn định góc (attitude) là quá trình chậm,
            // không yêu cầu phản ứng tức thời như Gyro.
            // Giá trị 0.1 là rất tốt để có vector trọng lực ổn định cho thuật toán Mahony.
            float ACCEL_LPF_ALPHA = 0.1f; // GIẢM XUỐNG 0.1: Chống góc nhảy loạn xạ gây bập bênh

            for (int i = 0; i < 3; i++)
            {
                gyroFiltered[i] = (1.0f - LPF_ALPHA) * gyroFiltered[i] + LPF_ALPHA * gyro[i];
                accFiltered[i] = (1.0f - ACCEL_LPF_ALPHA) * accFiltered[i] + ACCEL_LPF_ALPHA * acc[i];
            }

            // 4.3. Chạy thuật toán AHRS
            // SỬA LỖI: Sử dụng dữ liệu gia tốc ĐÃ ĐƯỢC LỌC (accFiltered) thay vì dữ liệu thô (acc).
            // Điều này cung cấp cho thuật toán một vector trọng lực ổn định hơn, ít bị ảnh hưởng bởi rung động.
            // SỬA LỖI: Xóa bỏ việc ánh xạ lại hệ tọa độ (remap).
            // Lý do: Thuật toán MahonyAHRS trong project này dường như được viết cho hệ tọa độ NED (North-East-Down),
            // trong đó vector trọng lực là [0, 0, +1g].
            // Cảm biến MPU6050 khi lắp với trục Z hướng xuống cũng cho ra dữ liệu trong hệ tọa độ tương tự (X-fwd, Y-right, Z-down).
            // Do đó, dữ liệu đã hiệu chuẩn (acc, gyroFiltered) có thể được đưa thẳng vào thuật toán mà không cần đảo dấu.
            // Việc đảo dấu các trục trước đây là không chính xác và gây ra sự không tương thích.
            MahonyAHRSupdateIMU(gyroFiltered[0], gyroFiltered[1], gyroFiltered[2],
                                accFiltered[0], accFiltered[1], accFiltered[2]);

            // ==========================================================
            // BÙ TRỪ HƯỚNG YAW (HEADING OFFSET)
            // Trừ đi 71.5 độ để đưa hướng hiện tại của máy bay về chuẩn 0 độ
            // ==========================================================
            // angle.yaw -= 71.5f;

            // Ép góc Yaw luôn nằm trong dải hợp lệ [-180, 180]
            if (angle.yaw > 180.0f)
                angle.yaw -= 360.0f;
            else if (angle.yaw < -180.0f)
                angle.yaw += 360.0f;
        }
        else
        {
            // While calibrating, keep angles at zero
            angle.roll = 0.0f;
            angle.pitch = 0.0f;
            angle.yaw = 0.0f;
        }

        // =========================================================================
#if DEBUG_BROOMSTICK == 1
        // === TUNING HỆ SỐ pitchInner.Kp BẰNG CÔNG TẮC 3 NẤC (CH5) ===
        {
            float pwm_ch5_tune = (float)rc_pwm_values[4]; // Sử dụng CH5 (Index 4)
            static uint8_t prev_tune_switch_state = 255;  // 255 để nhận biết lần chạy đầu tiên

            uint8_t current_tune_switch_state;
            if (pwm_ch5_tune > 1800.0f)
            {
                current_tune_switch_state = 2;
            } // Nấc CAO
            else if (pwm_ch5_tune < 1200.0f)
            {
                current_tune_switch_state = 0;
            } // Nấc THẤP
            else
            {
                current_tune_switch_state = 1;
            } // Nấc GIỮA

            if (prev_tune_switch_state == 255)
            {
                prev_tune_switch_state = current_tune_switch_state;
            }
            else if (prev_tune_switch_state == 1)
            {
                if (current_tune_switch_state == 2)
                {
                    pitchInner.Kp += 0.1f;
                } // Tăng Kp lên 0.1 mỗi lần gạt lên
                else if (current_tune_switch_state == 0)
                {
                    pitchInner.Kp -= 0.1f;
                } // Giảm Kp đi 0.1 mỗi lần gạt xuống
            }
            prev_tune_switch_state = current_tune_switch_state;

            if (pitchInner.Kp > 5.0f)
                pitchInner.Kp = 5.0f; // Giới hạn Kp an toàn
            if (pitchInner.Kp < 0.0f)
                pitchInner.Kp = 0.0f;
        }
#else
        // === (ĐÃ TẮT) TUNING HỆ SỐ BẰNG CÔNG TẮC 3 NẤC (CH5) ===
        // =========================================================================

        /* Vô hiệu hóa CH5 Tuning khi bay thực tế để tránh gạt nhầm
            float pwm_ch5_tune = (float)rc_pwm_values[4]; // Sử dụng CH5 (Index 4)
            static uint8_t prev_tune_switch_state = 255; // 255 để nhận biết lần chạy đầu tiên

            uint8_t current_tune_switch_state;
            if (pwm_ch5_tune > 1800.0f)      { current_tune_switch_state = 2; } // Nấc CAO
            else if (pwm_ch5_tune < 1200.0f) { current_tune_switch_state = 0; } // Nấc THẤP
            else                             { current_tune_switch_state = 1; } // Nấc GIỮA

            // Đồng bộ trạng thái ở lần chạy đầu tiên, tránh tự động trừ/cộng khi vừa khởi động
            if (prev_tune_switch_state == 255) {
                prev_tune_switch_state = current_tune_switch_state;
            }
            // Chỉ thay đổi giá trị khi công tắc được gạt từ vị trí GIỮA (1) sang CAO (2) hoặc THẤP (0)
            else if (prev_tune_switch_state == 1) {
                // Tune Kp vòng ngoài cho Pitch, mỗi lần gạt tăng/giảm 0.2
                if (current_tune_switch_state == 2)      { pitchOuter.Kp += 0.2f; } // Giữa -> Cao
                else if (current_tune_switch_state == 0) { pitchOuter.Kp -= 0.2f; } // Giữa -> Thấp
            }
            prev_tune_switch_state = current_tune_switch_state; // Cập nhật trạng thái cho lần sau

            // Giới hạn an toàn cho pitchOuter.Kp
            if (pitchOuter.Kp > 15.0f) pitchOuter.Kp = 15.0f;
            if (pitchOuter.Kp < 0.0f)  pitchOuter.Kp = 0.0f;
        }
        */
#endif

        // 5. Run PID controller
        PIDControl(gyroFiltered);

        // 6. KHÔNG CẦN DELAY: Task này giờ được đồng bộ bởi Task_Sensor
        // thông qua Message Queue. Nó sẽ tự động bị khóa lại ở OSQPend() đầu vòng lặp.

        // Đo thời gian thực thi của vòng lặp Angel
        g_angel_exec_us = __HAL_TIM_GET_COUNTER(&htim5);

        // Tăng biến đếm tần số
        g_angel_loop_hz++;
    }
}

/**
 * @brief Telemetry Task: Gửi xen kẽ JSON (Web) và Gói nhị phân (ANO)
 */
void Task_Telemetry(void *p_arg)
{
    (void)p_arg;
    OS_ERR err;

    while (1)
    {
        // ĐỌC CÁC CẢM BIẾN CHẬM (KHÍ ÁP, NHIỆT ĐỘ) TẠI ĐÂY
        // Việc này giải phóng vòng lặp PID (Task_Angel) khỏi các delay chặn,
        // giúp nó chạy đúng tần số 250Hz.
        Temperature = BMP180_GetTemperature(&hi2c1);
        Pressure = BMP180_GetPressure(&hi2c1, 2); // OSS = 2
#if USE_ANO_PROTOCOL == 0
        // ================= CHẾ ĐỘ WEB DASHBOARD =================
        // 1. Gửi chuỗi JSON cho Web Dashboard
        extern float expMode, expRoll, expPitch;
        printf("{\"t\":%.0f,\"r_tgt\":%.2f,\"r_act\":%.2f,\"p_tgt\":%.2f,\"p_act\":%.2f,"
               "\"rop\":%.2f,\"roi\":%.2f,\"rod\":%.3f,\"rip\":%.2f,\"rii\":%.2f,\"rid\":%.3f,"
               "\"pop\":%.2f,\"poi\":%.2f,\"pod\":%.3f,\"pip\":%.2f,\"pii\":%.2f,\"pid\":%.3f,"
               "\"m1\":%.0f,\"m2\":%.0f,\"m3\":%.0f,\"m4\":%.0f}\n",
               expMode, expRoll, angle.roll, expPitch, angle.pitch,
               rollOuter.Kp, rollOuter.Ki, rollOuter.Kd, rollInner.Kp, rollInner.Ki, rollInner.Kd,
               pitchOuter.Kp, pitchOuter.Ki, pitchOuter.Kd, pitchInner.Kp, pitchInner.Ki, pitchInner.Kd,
               motor_fr, motor_rr, motor_rl, motor_fl);

        // Trễ 5ms để tránh dính UART
        OSTimeDlyHMSM(0, 0, 0, 50, OS_OPT_TIME_HMSM_STRICT, &err); // Gửi JSON ở tần số 20Hz là đủ mượt cho Web

#else
        // ================= CHẾ ĐỘ ANO ĐỂ XEM MÔ HÌNH 3D =================
        // 2. Gửi Gói dữ liệu góc Euler nhị phân (Mô hình 3D) cho phần mềm ANO
        Send_EulerBUFF();
        OSTimeDlyHMSM(0, 0, 0, 2, OS_OPT_TIME_HMSM_STRICT, &err);

        ANO_Send_Motor_Speed((uint16_t)motor_fl, (uint16_t)motor_fr, (uint16_t)motor_rl, (uint16_t)motor_rr);

        // Delay phần còn lại của chu kỳ (Tần số gửi tổng khoảng 20Hz ~ 50ms)
        OSTimeDlyHMSM(0, 0, 0, 43, OS_OPT_TIME_HMSM_STRICT, &err);
#endif
    }
}

/**
 * @brief Router Task: Đọc Message Queue từ ISR và cập nhật hệ thống
 */
void Task_Router(void *p_arg)
{
    (void)p_arg;
    OS_ERR err;
    OS_MSG_SIZE msg_size;

    while (1)
    {
        // Chờ lệnh từ Web Dashboard
        char *msg = (char *)OSQPend(&Router_Q, 0, OS_OPT_PEND_BLOCKING, &msg_size, NULL, &err);

        if (err == OS_ERR_NONE && msg != NULL)
        {
            CPU_SR_ALLOC();

            // Sử dụng strncmp và atof để thay thế sscanf (Tránh lỗi linker _scanf_float)
            if (strncmp(msg, "WEN:", 4) == 0)
            {
                web_control_en = (uint8_t)atoi(&msg[4]);
            }
            else if (strncmp(msg, "THR:", 4) == 0)
            {
                web_throttle = (float)atof(&msg[4]);
            }
            else if (strncmp(msg, "ROL:", 4) == 0)
            {
                web_expRoll = (float)atof(&msg[4]);
            }
            else if (strncmp(msg, "PIT:", 4) == 0)
            {
                web_expPitch = (float)atof(&msg[4]);
            }
            else if (strncmp(msg, "ATU:", 4) == 0)
            {
                web_autotune_en = (uint8_t)atoi(&msg[4]);
                // ATU:0 = Off, ATU:1 = Fix Roll, ATU:2 = Fix Pitch, ATU:3 = Follow Both
            }

            // Bắt đầu vùng bảo vệ để ghi vào các biến PID
            CPU_CRITICAL_ENTER();
            if (strncmp(msg, "ROP:", 4) == 0)
            {
                rollOuter.Kp = (float)atof(&msg[4]);
            }
            else if (strncmp(msg, "ROI:", 4) == 0)
            {
                rollOuter.Ki = (float)atof(&msg[4]);
            }
            else if (strncmp(msg, "ROD:", 4) == 0)
            {
                rollOuter.Kd = (float)atof(&msg[4]);
            }
            else if (strncmp(msg, "RIP:", 4) == 0)
            {
                rollInner.Kp = (float)atof(&msg[4]);
            }
            else if (strncmp(msg, "RII:", 4) == 0)
            {
                rollInner.Ki = (float)atof(&msg[4]);
            }
            else if (strncmp(msg, "RID:", 4) == 0)
            {
                rollInner.Kd = (float)atof(&msg[4]);
            }
            else if (strncmp(msg, "POP:", 4) == 0)
            {
                pitchOuter.Kp = (float)atof(&msg[4]);
            }
            else if (strncmp(msg, "POI:", 4) == 0)
            {
                pitchOuter.Ki = (float)atof(&msg[4]);
            }
            else if (strncmp(msg, "POD:", 4) == 0)
            {
                pitchOuter.Kd = (float)atof(&msg[4]);
            }
            else if (strncmp(msg, "PIP:", 4) == 0)
            {
                pitchInner.Kp = (float)atof(&msg[4]);
            }
            else if (strncmp(msg, "PII:", 4) == 0)
            {
                pitchInner.Ki = (float)atof(&msg[4]);
            }
            else if (strncmp(msg, "PID:", 4) == 0)
            {
                pitchInner.Kd = (float)atof(&msg[4]);
            }
            CPU_CRITICAL_EXIT();
            // Kết thúc vùng bảo vệ
        }
    }
    
}

/**
 * @brief Task chuyên thu thập dữ liệu cảm biến (Producer)
 * @note Task này chạy ở tần số 250Hz, đọc dữ liệu từ MPU6050 và QMC5883,
 *       sau đó đóng gói và gửi cho Task_Angel qua Message Queue.
 */
void Task_Sensor(void *p_arg)
{
    (void)p_arg;
    OS_ERR err;
    SensorData_t local_sensor_data; // Struct cục bộ để đóng gói

    while (1)
    {
        // Reset timer để bắt đầu đo thời gian thực thi
        __HAL_TIM_SET_COUNTER(&htim5, 0);

        MPU6050_GetData();
        if (QMC_read(&qmc) == QMC_OK)
        {
            Mag[0] = qmc.Xaxis;
            Mag[1] = qmc.Yaxis;
            Mag[2] = qmc.Zaxis;
        }

        // Copy dữ liệu vào pool và gửi đi
        memcpy(sensor_pool[pool_ptr].Acel, Acel, sizeof(Acel));
        memcpy(sensor_pool[pool_ptr].Gyro, Gyro, sizeof(Gyro));
        memcpy(sensor_pool[pool_ptr].Mag, Mag, sizeof(Mag));

        OSQPost(&SensorData_Q, (void *)&sensor_pool[pool_ptr], sizeof(SensorData_t), OS_OPT_POST_FIFO, &err);
        pool_ptr = (pool_ptr + 1) % 5;

        // Ghi lại thời gian thực thi đã trôi qua (tính bằng micro-giây)
        g_sensor_exec_us = __HAL_TIM_GET_COUNTER(&htim5);

        // 5. Delay để duy trì tần số 250Hz
        OSTimeDlyHMSM(0, 0, 0, 4, OS_OPT_TIME_HMSM_STRICT, &err);

        // Tăng biến đếm tần số
        g_sensor_loop_hz++;
    }
}

/**
 * @brief Helper function to print statistics for a single task.
 */
static void PrintTaskStatus(OS_TCB *p_tcb, const char *p_name)
{
    OS_ERR err;
    CPU_STK_SIZE free_bytes;
    CPU_STK_SIZE used_bytes;




    // Lấy thông tin về Stack của task
    OSTaskStkChk(p_tcb, &free_bytes, &used_bytes, &err);
    if (err == OS_ERR_NONE)
    {
        uint32_t stack_size = p_tcb->StkSize;
        uint32_t stack_used_percent = (used_bytes * 100) / stack_size;
        // In thông tin ra màn hình, căn chỉnh cho đẹp
        printf("Task %-12s: CPU = %2d.%d%% | Stack = %4lu/%4lu (%2lu%%)\r\n",
               p_name,
               p_tcb->CPUUsage / 10, p_tcb->CPUUsage % 10,
               used_bytes, stack_size, stack_used_percent);
    }
    else
    {
        printf("Task %-12s: CPU = %2d.%d%% | Stack = Error checking\r\n",
               p_name,
               p_tcb->CPUUsage / 10, p_tcb->CPUUsage % 10);
    }
}

/**m
 * @brief Performance Monitoring Task.
 *        Periodically checks and prints CPU usage and stack watermarks.
 */
void Task_Monitor(void *p_arg)
{
    (void)p_arg;
    OS_ERR err;
    CPU_SR_ALLOC();

    // Các biến cục bộ để lấy giá trị từ biến toàn cục một cách an toàn
    uint32_t sensor_hz = 0;
    uint32_t angel_hz = 0;
    uint32_t sensor_exec_us = 0;
    uint32_t angel_exec_us = 0;

    OSTimeDlyHMSM(0, 0, 2, 0, OS_OPT_TIME_HMSM_STRICT, &err); // Chờ 2s để hệ thống ổn định

    while (1)
    {
        // Chờ 1 giây
        OSTimeDlyHMSM(0, 0, 1, 0, OS_OPT_TIME_HMSM_STRICT, &err);

        // Sao chép an toàn các biến toàn cục vào biến cục bộ
        CPU_CRITICAL_ENTER();
        sensor_hz = g_sensor_loop_hz;
        g_sensor_loop_hz = 0;
        angel_hz = g_angel_loop_hz;
        g_angel_loop_hz = 0;
        sensor_exec_us = g_sensor_exec_us;
        angel_exec_us = g_angel_exec_us;
        CPU_CRITICAL_EXIT();

        printf("\r\n========== SYSTEM PERFORMANCE MONITOR ==========\r\n");
        printf("Total CPU Usage : %d%%\r\n", OSStatTaskCPUUsage);
        printf("Number of Tasks : %d\r\n", OSTaskQty);
        printf("----------------------------------------------\r\n");
        printf("Task Frequencies & Execution Times:\r\n");
        printf("- Task Sensor     : %4u Hz | %4u us\r\n", sensor_hz, sensor_exec_us);
        printf("- Task Angel      : %4u Hz | %4u us\r\n", angel_hz, angel_exec_us);
        printf("----------------------------------------------\r\n");
        printf("Per-Task Statistics:\r\n");

        // In ra thông tin của từng task
        PrintTaskStatus(&TaskSensorTCB, "Sensor");
        PrintTaskStatus(&TaskAngelTCB, "Angel");
        PrintTaskStatus(&TaskTelemetryTCB, "Telemetry");
        PrintTaskStatus(&TaskRouterTCB, "Router");
        PrintTaskStatus(&TaskMonitorTCB, "Monitor");

        printf("==============================================\r\n");
    }
}

// khong cho no doc cam bien vao task xu ly tu the va pid vi no se lam chamvi no se lam cham