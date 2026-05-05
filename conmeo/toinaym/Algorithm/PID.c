#include "includes.h"

#include "stm32f4xx_hal.h"

/* RC_PWM.h được include qua includes.h → rc_pwm[] sẵn sàng dùng */

// =========================================================================
// CÔNG TẮC DEBUG: CHẾ ĐỘ PASSTHROUGH
// - Đặt là 1: Bỏ qua toàn bộ PID, xuất thẳng tín hiệu ga ra 4 động cơ.
//            Dùng để kiểm tra chiều quay động cơ và phản ứng của ESC.
// - Đặt là 0: Chạy chế độ bay bình thường với PID.
#define MOTOR_TEST_PASSTHROUGH 0

extern TIM_HandleTypeDef htim5; 

extern TIM_HandleTypeDef htim3;
const float OUTER_INT_MAX = 40.0f;      // gioi han tich phan vong ngoai - goc 
// gioi han bien errSum cua vong PID goc . neu sai so cong don qua 40 do no se cat . chong ket ga 

// gioi han tich phan vong trong - toc do goc. gioi han do bu tru cau Gyro 
const float INNER_INT_MAX = 40.0f;      
// gioi han PID chi can thiep 30% dong co tranh PID sai thi no lai sai 
const float PWM_OUT_MAX = 500.0f;       
// // nguong ga cat canh 
const float TAKEOFF_THROTTLE = 1360.0f; 
// Thêm Deadband cho góc (đơn vị: độ)
// Nếu sai số góc (roll, pitch) nhỏ hơn giá trị này, coi nhưMOTOR_TEST_PASSTHROUGH bằng 0 để tránh
// các dao động nhỏ và tiếng ồn của động cơ khi drone gần như cân bằng.
const float ANGLE_DEADBAND = 1.0f; // Nới khoảng chết góc lên 3 độ

#define DEBUG_BROOMSTICK 0 // TẮT CHẾ ĐỘ CÁN CHỔI ĐỂ TUNE

// mong muon -> tinh toan ->  hanh dong 
PID_t rollInner, rollOuter, pitchInner, pitchOuter, yawInner, yawOuter;
//roll，pitch，yaw // tin hieu dau vao -setpoint 
//chua goc nghieng va ga mong muon ma khi ta thuc hien tren tay cam rc 
float expRoll, expPitch, expYaw, expMode;
// tin hieu dau ra PID  
float pidRoll, pidPitch, pidYaw, pidThr;

// Tín hiệu PWM cuối cùng cho từng động cơ (1000-2000us)
// Đặt tên theo vị trí để dễ nhận biết:
float motor_fr; // Front-Right (Trước-Phải)
float motor_rr; // Rear-Right  (Sau-Phải)
float motor_rl; // Rear-Left   (Sau-Trái)
float motor_fl; // Front-Left  (Trước-Trái)
//

// tin hieu goc  do cam bien MPU6050 do duoc
extern Angle angle;


extern float Height;
/* PWM_IN_CH removed - not defined anywhere, legacy IC capture variable */


volatile float deltaT = 0.003f;
//int correctFlag = -1;		/

enum YAW_STATE {
    YAW_STABLE, 
    YAW_ROTATE  
};
enum FLY_STATE {
    HOVER,      
    NOT_HOVER   
};


enum YAW_STATE yawState = YAW_STABLE;
enum FLY_STATE flyState = NOT_HOVER;

float targetYaw = 0.0f, targetHeight = 200.0f;

// Cờ chốt an toàn: 0 = Đang khóa, 1 = Đã mở khóa
static uint8_t is_safe_to_fly = 0; 

// === CÁC BIẾN NHẬN TỪ WEB DASHBOARD ===
float web_throttle = 1000.0f;
float web_expRoll  = 0.0f;
float web_expPitch = 0.0f;
uint8_t web_control_en = 0; // 0 = RC Control, 1 = Web Control
uint8_t web_autotune_en = 0; // 0 = Off, 1 = Fix Roll, 2 = Fix Pitch, 3 = Follow Both
const float AUTOTUNE_THRESHOLD = 6.0f; // Ngưỡng dao động để trigger auto-tune (độ)


void PID_Init(void){
#if DEBUG_BROOMSTICK == 1
    // === CHẾ ĐỘ CÁN CHỔI (BROOMSTICK MODE) - BẮT ĐẦU TUNE LẠI TỪ ĐẦU ===
    // Mục tiêu: Tune vòng trong (Inner Loop) của trục PITCH trước.
    // Các trục khác sẽ bị khóa cứng trong hàm PIDControl().

	// --- TẮT HOÀN TOÀN TRỤC ROLL ---
	rollOuter.Kp = 0.0f;  // Tắt hẳn vòng ngoài
    rollOuter.Ki = 0.0f;	
    rollOuter.Kd = 0.0f;	

    rollInner.Kp = 0.0f;
    rollInner.Ki = 0.0f;	
    rollInner.Kd = 0.0f;

    // --- CẤU HÌNH ĐỂ TUNE TRỤC PITCH ---
    // CẬP NHẬT PHƯƠNG PHÁP TUNE: Dựa trên phản hồi của bạn, việc tắt hoàn toàn vòng ngoài (Kp=0)
    // làm cho drone quá nhạy cảm và dễ lật. Đây là một nhận xét rất chính xác.
    //
    // GIẢI PHÁP MỚI: Chúng ta sẽ đặt Kp vòng ngoài ở một giá trị nhỏ (ví dụ 1.0f).
    // Điều này sẽ tạo ra một lực "tự cân bằng" nhẹ, giúp ghì drone về vị trí 0 độ,
    // làm cho việc tune vòng trong trở nên dễ dàng và an toàn hơn rất nhiều.
	pitchOuter.Kp = 1.0f;
    pitchOuter.Ki = 0.0f;	
    pitchOuter.Kd = 0.0f;	

//	0.6 - 1.2 là dải Kp thường thấy cho trục Pitch của F450 với động cơ A2212. Bắt đầu từ 0.8 để an toàn.
    pitchInner.Kp = 0.8f;  // Bắt đầu tune Kp từ giá trị thấp này (an toàn cho F450/A2212)
    pitchInner.Ki = 0.0f;	
	pitchInner.Kd = 0.0f;  // Bắt buộc Kd = 0 khi đang tìm Kp
#else
	// roll

	// === ĐÃ TUNING XONG - BẬT LẠI TOÀN BỘ ===
	rollOuter.Kp = 0.0f;    // TĂNG MẠNH Kp vòng ngoài để ép về 0 độ thật nhanh (Snap to level)
    rollOuter.Ki = 0.0f;	
    rollOuter.Kd = 0.0f;	

    rollInner.Kp = 2.4f;    // Tăng Kp vòng trong để tạo lực "cứng ngắc"
    rollInner.Ki = 0.0f;	// BẬT KHÂU I (Rất quan trọng để triệt tiêu sai số dư, ép về đúng 0)
    rollInner.Kd = 0.003f;  // Tăng nhẹ Kd để hãm lực P mạnh

    // pitch


	pitchOuter.Kp = 2.5f;	// TĂNG MẠNH vòng ngoài
    pitchOuter.Ki = 0.0f;	
    pitchOuter.Kd = 0.0f;	

    pitchInner.Kp = 1.8f;	// Tăng Kp vòng trong
    pitchInner.Ki = 1.0f;	// BẬT KHÂU I
	pitchInner.Kd = 0.003f;
	
#endif

	
//    // Yaw
	yawOuter.Kp = 0.0f;
    yawOuter.Ki = 0.0f;
    yawOuter.Kd = 0.0f;

    yawInner.Kp = 0.0f;
    yawInner.Ki = 0.0f;
    yawInner.Kd = 0.0f;
}

static float limit(float x, float minv, float maxv) {
	return x < minv ? minv : (x > maxv ? maxv : x);
}

float serialPIDcontrol(float errOuter, float omega, PID_t *outer, PID_t *inner) {
	// 1. Vòng ngoài (Angle Loop)
	outer->err = errOuter;
	
	if (fabsf(outer->err) < ANGLE_DEADBAND) {
		outer->err = 0.0f;
	}

	// Tạm thời tắt cộng dồn I-term để tập trung tuning P và D
	// if (is_safe_to_fly && expMode > TAKEOFF_THROTTLE) {
	// 	outer->errSum = limit(outer->errSum + outer->err * deltaT, -OUTER_INT_MAX, OUTER_INT_MAX);
	// } else {
	// 	outer->errSum = 0.0f;
	// }
	outer->errSum = 0.0f;

	outer->outputP = outer->Kp * outer->err;
	outer->outputI = outer->Ki * outer->errSum;
	outer->outputD = outer->Kd * (outer->err - outer->errLast) / (deltaT + 0.0001f); // Tránh chia cho 0
	outer->errLast = outer->err;

	outer->output = outer->outputP + outer->outputI + outer->outputD;

	// 2. Vòng trong (Angular Rate Loop)
	float targetOmega = outer->output;
	inner->err = targetOmega - omega;

	// BẬT LẠI KHÂU I ĐỂ MÁY BAY ÉP VỀ ĐÚNG 0 ĐỘ VÀ CÓ LỰC GHÌ
	if (is_safe_to_fly == 1 && expMode > 1150.0f) { // Nới lỏng điều kiện để I-term hoạt động ngay khi vừa tăng ga
		inner->errSum = limit(inner->errSum + inner->err * deltaT, -INNER_INT_MAX, INNER_INT_MAX);
	} else {
		inner->errSum = 0.0f;
	}

	inner->outputP = inner->Kp * inner->err;
	inner->outputI = inner->Ki * inner->errSum;
	inner->outputD = inner->Kd * (inner->err - inner->errLast) / (deltaT + 0.0001f);
	inner->errLast = inner->err;

	inner->output = inner->outputP + inner->outputI + inner->outputD;
	inner->output = limit(inner->output, -PWM_OUT_MAX, PWM_OUT_MAX);

	return inner->output;
}

float singlePIDcontrol(float omega, PID_t *pid) {
	pid->err = expYaw - omega;
	// Tạm thời tắt cộng dồn I-term để tập trung tuning P và D
	// if (is_safe_to_fly && expMode > TAKEOFF_THROTTLE) {
    //     pid->errSum = limit(pid->errSum + pid->err * deltaT, -OUTER_INT_MAX, OUTER_INT_MAX);
    // } else {
    //     pid->errSum = 0.0f;
    // }
	pid->errSum = 0.0f;
	pid->outputP = pid->Kp * pid->err;
	pid->outputI = pid->Ki * pid->errSum;
	pid->outputD = pid->Kd * (pid->err - pid->errLast) / (deltaT + 0.0001f); // SỬA KHÂU D, thêm 0.0001f để tránh chia cho 0
	
	pid->output = pid->outputP + pid->outputI + pid->outputD;
	pid->errLast = pid->err; // FIX BUG KHÂU D
	pid->output = limit(pid->output, -PWM_OUT_MAX, PWM_OUT_MAX);
	
	return pid->output;
}

void PIDControl(float *gyroFiltered)
{
	// SỬA LỖI LOGIC: Không tính deltaT ở đây nữa.
	// deltaT giờ được tính ở đầu Task_Angel và là biế'Service Worker'n toàn cục.
	// === BƯỚC 1: ĐỌC DỮ LIỆU TAY CẦM TỪ BIẾN TOÀN CỤC ===
	// Biến rc_pwm_values được cập nhật trong ngắt, chỉ cần đọc ở đây.
	uint16_t PwmInThrottle = rc_pwm_values[RC_CHAN_IDX_THROTTLE];
	uint16_t PwmInArmSwitch = rc_pwm_values[RC_CHAN_IDX_ARM]; // Sử dụng CH6 làm công tắc Arming

	// === BƯỚC 2: MAPPING DẢI GA (THROTTLE) TỪ TAY CẦM SANG CHUẨN 1000-2000 ===
	// Dải tay cầm: Min = 1291, Max = 1691. Hệ số nhân: (2000 - 1000) / (1691 - 1291) = 2.5
	float mapped_throttle = (PwmInThrottle - 1291.0f) * 2.5f + 1000.0f;
	mapped_throttle = limit(mapped_throttle, 1000.0f, 2000.0f); // Ép an toàn trong dải 1000 - 2000
	
#if DEBUG_BROOMSTICK == 1
    // Ép ga xuất ra 1400us khi cần ga ở vị trí giữa (1400 - 1550) để tune cho chính xác
    if (mapped_throttle >= 1400.0f && mapped_throttle <= 1550.0f) {
        mapped_throttle = 1400.0f;
    }
#endif

	// Luôn lấy ga từ tay cầm (RC), bỏ quyền ghi đè từ Web
	expMode = limit(mapped_throttle, 1000.0f, 1700.0f);

#if (MOTOR_TEST_PASSTHROUGH == 1)
    // =========================================================================
    // === CHẾ ĐỘ DEBUG: PASSTHROUGH - BỎ QUA PID ==============================
    // =========================================================================
    // Ở chế độ này, tín hiệu ga từ tay cầm sẽ được xuất thẳng ra 4 động cơ.
    // Drone sẽ không có khả năng tự cân bằng.
    
    motor_fr = mapped_throttle;
    motor_rr = mapped_throttle;
    motor_rl = mapped_throttle;
    motor_fl = mapped_throttle;

#else
    // =========================================================================
    // === CHẾ ĐỘ BAY BÌNH THƯỜNG: SỬ DỤNG PID =================================
    // =========================================================================
	// === BƯỚC 3: ĐỌC TÍN HIỆU ĐIỀU KHIỂN GÓC TỪ TAY CẦM KÈM DEADBAND ===
	// Đọc giá trị Roll/Pitch từ RC và thêm khoảng chết (Deadband) xung quanh 1500 (1460 - 1540).
	// Giúp bỏ qua các rung động nhỏ của tay, đảm bảo máy bay thăng bằng tuyệt đối khi cất cánh.
	float rc_roll = (float)rc_pwm_values[RC_CHAN_IDX_ROLL];
	float rc_pitch = (float)rc_pwm_values[RC_CHAN_IDX_PITCH];
	
	if (rc_roll > 1460.0f && rc_roll < 1540.0f) rc_roll = 1500.0f;
	if (rc_pitch > 1460.0f && rc_pitch < 1540.0f) rc_pitch = 1500.0f;

#if DEBUG_BROOMSTICK == 1
	// Ép cứng mục tiêu là 0 độ để tune trên cán chổi
	expRoll   = 0.0f; 
	expPitch  = 0.0f; 
#else
    // Khóa tay lái Roll, Pitch về 0 độ (Tự động thăng bằng, bỏ qua tay cầm)
    if (web_control_en == 1) {
        // Auto-tune logic: khi dao động quá lớn, smooth convergence từ actual về 0
        // Nếu không bật auto-tune, dùng web_expRoll/Pitch trực tiếp
        if (web_autotune_en == 1 || web_autotune_en == 3) {
            float roll_error = fabsf(web_expRoll - angle.roll);
            if (roll_error > AUTOTUNE_THRESHOLD) {
                // Khi dao động quá lớn: smooth blend (70% actual, 30% target 0)
                expRoll = angle.roll * 0.7f + 0.0f * 0.3f;
            } else {
                // Dần dần kéo về 0
                expRoll = web_expRoll * 0.5f + 0.0f * 0.5f;
            }
        } else {
            expRoll = web_expRoll;
        }

        if (web_autotune_en == 2 || web_autotune_en == 3) {
            float pitch_error = fabsf(web_expPitch - angle.pitch);
            if (pitch_error > AUTOTUNE_THRESHOLD) {
                // Khi dao động quá lớn: smooth blend (70% actual, 30% target 0)
                expPitch = angle.pitch * 0.7f + 0.0f * 0.3f;
            } else {
                // Dần dần kéo về 0
                expPitch = web_expPitch * 0.5f + 0.0f * 0.5f;
            }
        } else {
            expPitch = web_expPitch;
        }
    } else {
	    expRoll   = 0.0f; 
	    expPitch  = 0.0f;
    }
#endif
	
	expYaw    = angle.yaw;   

	// =========================================================================


	// === BƯỚC 4: TÍNH TOÁN PID ===
    // TẠO BẢN SAO CỤC BỘ CỦA DỮ LIỆU GÓC ĐỂ TRÁNH RACE CONDITION
    // Task tính góc (Task_Angel) có thể cập nhật biến `angle` toàn cục bất cứ lúc nào.
    // Việc sao chép `angle` vào `local_angle` bên trong một vùng tranh chấp (critical section)
    // đảm bảo rằng bộ điều khiển PID luôn làm việc với một bộ dữ liệu (roll, pitch, yaw) nhất quán.
    Angle local_angle;

    // SỬA LỖI RACE CONDITION: Bọc các lệnh gọi PID trong critical section
    // để đảm bảo các hệ số Kp/Ki/Kd không bị Task_Router thay đổi giữa chừng.
    CPU_SR_ALLOC();
    CPU_CRITICAL_ENTER();

    local_angle = angle; // Sao chép an toàn

	// Tính toán PID cho Roll và Pitch
	pidRoll = serialPIDcontrol(expRoll - local_angle.roll, gyroFiltered[0] * RAD_TO_DEGREE, &rollOuter, &rollInner);     // Gyro X -> Roll
	pidPitch = serialPIDcontrol(expPitch - local_angle.pitch, gyroFiltered[1] * RAD_TO_DEGREE, &pitchOuter, &pitchInner);  // Gyro Y -> Pitch

    CPU_CRITICAL_EXIT();
    
	// Xử lý PID cho Yaw
	if (expMode > TAKEOFF_THROTTLE && fabsf(expYaw) < 5.0f) { // Nếu đang bay ổn định và không ra lệnh xoay
		if (yawState != YAW_STABLE) {
			yawState = YAW_STABLE;
			targetYaw = local_angle.yaw;
			yawOuter.errSum = yawInner.errSum = 0.0f;
		}
		float errYaw = targetYaw - local_angle.yaw;
		if (errYaw < -180.0f) errYaw += 360.0f;
		else if (errYaw > 180.0f) errYaw -= 360.0f;
		pidYaw = serialPIDcontrol(errYaw, gyroFiltered[2] * RAD_TO_DEGREE, &yawOuter, &yawInner); // Gyro Z -> Yaw
	} else { // Nếu đang cất cánh hoặc đang ra lệnh xoay
		if (yawState != YAW_ROTATE) {
			yawState = YAW_ROTATE;
			yawOuter.errSum = yawInner.errSum = 0.0f;
		}
		pidYaw = singlePIDcontrol(gyroFiltered[2] * RAD_TO_DEGREE, &yawInner);
	}

#if DEBUG_BROOMSTICK == 1
    // Khóa hoàn toàn Roll và Yaw để chỉ test Pitch trên cán chổi
    pidRoll = 0.0f;
    pidYaw = 0.0f;
#endif

	// === BƯỚC 5: TRỘN KÊNH (MOTOR MIXING) VÀ XUẤT LỆNH RA ĐỘNG CƠ ===
	// Trộn giá trị Ga (expMode) với các giá trị hiệu chỉnh PID để ra lệnh cho từng motor.
	// Giả định cấu hình Quad-X:
	// - motor_fr (Trước-Phải): Quay cùng chiều kim đồng hồ (CW)
	// - motor_rl (Sau-Trái):    Quay cùng chiều kim đồng hồ (CW)
	// - motor_fl (Trước-Trái):  Quay ngược chiều kim đồng hồ (CCW)
	// - motor_rr (Sau-Phải):   Quay ngược chiều kim đồng hồ (CCW)
	//
	// Cấu trúc: Throttle + Roll_Correction + Pitch_Correction + Yaw_Correction

	motor_fr = limit(expMode - pidRoll - pidPitch - pidYaw, 1000, 2000); // Motor 1 (Phía Trước: TRỪ)
	motor_rr = limit(expMode - pidRoll + pidPitch + pidYaw, 1000, 2000); // Motor 2 (Phía Sau: CỘNG)
	motor_rl = limit(expMode + pidRoll + pidPitch - pidYaw, 1000, 2000); // Motor 3 (Phía Sau: CỘNG)
	motor_fl = limit(expMode + pidRoll - pidPitch + pidYaw, 1000, 2000); // Motor 4 (Phía Trước: TRỪ)

#endif // MOTOR_TEST_PASSTHROUGH

	// === BƯỚC 6: KIỂM TRA AN TOÀN VÀ GỬI TÍN HIỆU PWM ===
	// Logic Arming
	if (web_control_en == 1) {
		// Ở chế độ Web: Tự động mở khóa (Arm) nếu người dùng kéo ga Web về mức thấp nhất
		if (web_throttle <= 1050) {
			is_safe_to_fly = 1;
		}
	} else {
		// Logic Arming bằng tay cầm (RC)
		if (PwmInArmSwitch < 1500) {
			is_safe_to_fly = 0; // Công tắc tắt -> Khóa an toàn
		}
		else if (PwmInArmSwitch >= 1500 && mapped_throttle <= 1050) {
			is_safe_to_fly = 1; // Công tắc bật & ga đã kéo về đáy -> Đủ điều kiện mở khóa an toàn
		}
	}

	// Chỉ cho phép động cơ quay khi CHỐT ĐÃ MỞ và người dùng đẩy ga lên
	float active_throttle = (web_control_en == 1) ? web_throttle : mapped_throttle;
	if (is_safe_to_fly == 1 && active_throttle > 1050)
	{
			__HAL_TIM_SET_COMPARE(&htim3, TIM_CHANNEL_1, (uint32_t)motor_fr);
			__HAL_TIM_SET_COMPARE(&htim3, TIM_CHANNEL_2, (uint32_t)motor_rr);
			__HAL_TIM_SET_COMPARE(&htim3, TIM_CHANNEL_3, (uint32_t)motor_rl);
			__HAL_TIM_SET_COMPARE(&htim3, TIM_CHANNEL_4, (uint32_t)motor_fl);
	}
	else // Nếu chốt CHƯA MỞ, hoặc ga đang ở mức thấp nhất
	{
		__HAL_TIM_SET_COMPARE(&htim3, TIM_CHANNEL_1, 1000);
		__HAL_TIM_SET_COMPARE(&htim3, TIM_CHANNEL_2, 1000);
		__HAL_TIM_SET_COMPARE(&htim3, TIM_CHANNEL_3, 1000);
		__HAL_TIM_SET_COMPARE(&htim3, TIM_CHANNEL_4, 1000);
	}
}


void PID_Time_Init(void) {


HAL_TIM_Base_Start(&htim5);

}

float Get_PID_Time(void) {


	float temp = 0.0f;
    
    // Đọc giá trị bộ đếm hiện tại (số micro-giây đã trôi qua)
    uint32_t now = __HAL_TIM_GET_COUNTER(&htim5); 
    
    // Reset bộ đếm về 0 để đo cho chu kỳ tiếp theo
    __HAL_TIM_SET_COUNTER(&htim5, 0);
    
    // Chia cho 1.000.000 để quy đổi từ micro-giây (us) sang giây (s)
    temp = (float)now / 1000000.0f;
    
    return temp;



}
