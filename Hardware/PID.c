#include "stm32f10x.h"
#include "PID.h"
#include "app_usart2.h"     // 获取 IR_Data_number[]
#include "Delay.h"
#include <math.h>

// ==================== PID 参数 ====================
#define KP                   1.3f
#define KI                   0.0f
#define KD                   0.25f

#define LOST_COUNT_EDGE      8
#define LOST_COUNT_MAX       8
// ====================================================

static uint8_t lost_count = 0;
static int16_t last_valid_pos = 0;
static float last_derivative = 0.0f;
static float OutSpeed;

tPID PID_Tracking;
extern volatile uint8_t LineFlag;

void Tracking_Reset(void)
{
    lost_count = 0;
    last_valid_pos = 0;
    last_derivative = 0.0f;
    PID_Init();
}

void PID_Init(void) 
{
    PID_Tracking.Kp = KP;
    PID_Tracking.Ki = KI;
    PID_Tracking.Kd = KD;
    PID_Tracking.SetPoint = 0.0;
    PID_Tracking.last_error = 0.0;
    PID_Tracking.integral = 0.0;
}

// 传感器已通过 USART2 串口读取，无需 GPIO 初始化
void Tracking_Init(void) 
{
    Tracking_Reset();
}

/*
 * 8路加权位置计算
 * IR_Data_number[i] == 0 → 检测到黑线
 * IR_Data_number[i] == 1 → 白地
 */
int16_t GetWeightedPosition(void) 
{
    uint8_t count = 0;
    int16_t sum = 0;

    static const int16_t weights[8] = {
        WEIGHT_L4, WEIGHT_L3, WEIGHT_L2, WEIGHT_L1,
        WEIGHT_R1, WEIGHT_R2, WEIGHT_R3, WEIGHT_R4
    };

    for (uint8_t i = 0; i < 8; i++)
    {
        if (IR_Data_number[i] == 0)     // 检测到黑线
        {
            sum += weights[i];
            count++;
        }
    }

    if (count == 0) 
        return last_valid_pos;
    
    last_valid_pos = sum / count;
    return last_valid_pos;
}

void PID_Caculate(float setpoint, float current_position) 
{
    float error = setpoint - current_position;

    if (fabs(error) > 2) {
        PID_Tracking.integral += error;
        if (PID_Tracking.integral > 100) PID_Tracking.integral = 100;
        if (PID_Tracking.integral < -100) PID_Tracking.integral = -100;
    }

    float derivative = error - PID_Tracking.last_error;
    derivative = 0.7f * last_derivative + 0.3f * derivative;
    last_derivative = derivative;

    OutSpeed = PID_Tracking.Kp * error
             + PID_Tracking.Ki * PID_Tracking.integral
             + PID_Tracking.Kd * derivative;

    if (OutSpeed > MAX_CORRECTION) OutSpeed = MAX_CORRECTION;
    if (OutSpeed < -MAX_CORRECTION) OutSpeed = -MAX_CORRECTION;

    PID_Tracking.last_error = error;
}

float Tracking_Task(int16_t* Speed) 
{
    int16_t position = GetWeightedPosition();

    // 8路全为 1（全白）→ 丢失黑线
    uint8_t all_lost = 1;
    for (uint8_t i = 0; i < 8; i++)
    {
        if (IR_Data_number[i] == 0)
        {
            all_lost = 0;
            break;
        }
    }

    if (all_lost) {
        lost_count++;
        if (lost_count > LOST_COUNT_EDGE && abs(last_valid_pos) >= 40) {
            Speed[0] = 0;
            Speed[1] = 0;
            LineFlag = 1;
            return 0;
        }
        if (lost_count > LOST_COUNT_MAX) {
            Speed[0] = 0;
            Speed[1] = 0;
            LineFlag = 1;
            return 0;
        }
    } else {
        lost_count = 0;
        last_valid_pos = position;
    }

    PID_Caculate(PID_Tracking.SetPoint, (float)position);

    int16_t left_speed  = TRACK_BASE_SPEED + (int16_t)(OutSpeed + 0.5f);
    int16_t right_speed = TRACK_BASE_SPEED - (int16_t)(OutSpeed + 0.5f);

    if (left_speed > MAX_SPEED) left_speed = MAX_SPEED;
    if (left_speed < MIN_SPEED) left_speed = MIN_SPEED;
    if (right_speed > MAX_SPEED) right_speed = MAX_SPEED;
    if (right_speed < MIN_SPEED) right_speed = MIN_SPEED;

    Speed[0] = left_speed;
    Speed[1] = right_speed;

    return (float)position;
}

// 黑线丢失检测
// 返回 1: 确认丢失黑线；返回 0: 正常
uint8_t DetectLineLost(void)
{
    static uint8_t white_count = 0;
    static uint8_t black_count = 0;
    static uint8_t last_is_black = 0;
    
    uint8_t current_is_black = 0;
    
    // 任意传感器看到黑线(0)即认为在黑线上
    for (uint8_t i = 0; i < 8; i++)
    {
        if (IR_Data_number[i] == 0)
        {
            current_is_black = 1;
            break;
        }
    }
    
    // 状态机
    if(current_is_black == 0 && last_is_black == 1) {
        white_count++;
        black_count = 0;
        if(white_count >= 3) {
            white_count = 0;
            last_is_black = 0;
            return 1;
        }
    }
    else if(current_is_black == 1 && last_is_black == 0) {
        black_count++;
        white_count = 0;
        if(black_count >= 2) {
            last_is_black = 1;
            black_count = 0;
        }
    }
    else if(current_is_black == 1 && last_is_black == 1) {
        black_count = 0;
        white_count = 0;
    }
    else if(current_is_black == 0 && last_is_black == 0) {
        white_count = 0;
        black_count = 0;
    }
    
    return 0;
}
