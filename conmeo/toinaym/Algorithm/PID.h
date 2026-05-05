#ifndef __PID_H__
#define __PID_H__

// ĐỊNH NGHĨA CÁC KÊNH RC ĐỂ CODE DỄ ĐỌC VÀ NHẤT QUÁN
// Các index này phải khớp với thứ tự trong mảng rc_pwm_values[]
#define RC_CHAN_IDX_THROTTLE    0 // CH1
#define RC_CHAN_IDX_ROLL        1 // CH2
#define RC_CHAN_IDX_PITCH       2 // CH3
#define RC_CHAN_IDX_YAW         3 // CH4
#define RC_CHAN_IDX_TUNE_LPF    4 // CH5 - Dùng để tune LPF
#define RC_CHAN_IDX_ARM         5 // CH6 - Dùng để Arm/Disarm
#define RC_CHAN_IDX_SAVE        6 // CH7 - Dùng để lưu vào Flash

extern volatile float deltaT;

// PID 控制结构体
typedef struct {
    float err;      // sai so hien tai  e.g vi du gat can bay nghieng 20 do nhung mahony tinh ra nghieng 5 do => sai so la 15 do 
    float errLast;  // sai so truoc do , xem su thay doi cua sai so de tinh thanh phan D -  vi phan 
    float errSum;   // 
    float Kp;       // 比例系数
    float Ki;       // 积分系数
    float Kd;       // 微分系数
    float output;   //PID 输出
    float outputP;  // 比例输出
    float outputI;  // 积分输出
    float outputD;  // 微分输出
    int cnt;
} PID_t;

void PID_Init(void);
void PIDControl(float *gyroFiltered);
void PID_Time_Init(void);
float Get_PID_Time(void);

#endif
