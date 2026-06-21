#include "stm32f10x.h"
#include "PID.h"
#include <math.h>
#include "hwt101.h"
#include "Delay.h"
#include "stm32f10x_tim.h"

// ==================== 用户可调参数 ====================
#define ANGLE_DERIVATIVE_LIMIT 55.0f
#define MAX_SPEED           75
#define MIN_SPEED           -75
#define MAX_CORRECTION      100
#define TRACK_BASE_SPEED    65

    
#define KP                   1.3f
#define KI                   0.0f
#define KD                   0.25f

// 丢失计数阈值
#define LOST_COUNT_EDGE      8
#define LOST_COUNT_MAX       8

// 传感器权重
#define WEIGHT_L2   -85
#define WEIGHT_L1   -55
#define WEIGHT_M     0
#define WEIGHT_R1    55
#define WEIGHT_R2    85
// ====================================================

// 红外传感器引脚定义
// 注意：这里直接读取GPIO电平
#define M   GPIO_ReadInputDataBit(GPIOA, GPIO_Pin_2)
#define L1  GPIO_ReadInputDataBit(GPIOA, GPIO_Pin_3)
#define L2  GPIO_ReadInputDataBit(GPIOA, GPIO_Pin_4)
#define R1  GPIO_ReadInputDataBit(GPIOA, GPIO_Pin_5)
#define R2  GPIO_ReadInputDataBit(GPIOB, GPIO_Pin_0)

static uint8_t lost_count = 0;
static int16_t last_valid_pos = 0;
static float last_derivative = 0.0f;

void Tracking_Reset(void)
{
    lost_count = 0;
    last_valid_pos = 0;
    last_derivative = 0.0f;
    PID_Init();
}

tPID PID_Tracking;
extern volatile uint8_t LineFlag;
static float OutSpeed;

void PID_Init(void) 
{
    PID_Tracking.Kp = KP;
    PID_Tracking.Ki = KI;
    PID_Tracking.Kd = KD;
    PID_Tracking.SetPoint = 0.0;
    PID_Tracking.last_error = 0.0;
    PID_Tracking.integral = 0.0;
}

// 【核心修复1】GPIO初始化改为浮空输入
void Tracking_Init(void) 
{
    RCC_APB2PeriphClockCmd(RCC_APB2Periph_GPIOA, ENABLE);
    RCC_APB2PeriphClockCmd(RCC_APB2Periph_GPIOB, ENABLE);
    
    GPIO_InitTypeDef GPIO_InitStructure;
    GPIO_InitStructure.GPIO_Mode = GPIO_Mode_IPU; 
    GPIO_InitStructure.GPIO_Speed = GPIO_Speed_50MHz;     
    
    GPIO_InitStructure.GPIO_Pin = GPIO_Pin_2 | GPIO_Pin_3 | GPIO_Pin_4 | GPIO_Pin_5;
    GPIO_Init(GPIOA, &GPIO_InitStructure);
    
    GPIO_InitStructure.GPIO_Pin = GPIO_Pin_0;
    GPIO_Init(GPIOB, &GPIO_InitStructure);
}

int16_t GetWeightedPosition(void) 
{
    uint8_t count = 0;
    int16_t sum = 0;

    // 【核心修复2】传感器逻辑反转：检测到黑线为0，未检测到为1
    // 所以这里判断 !M (即M为0) 表示检测到黑线
    if (!M)  { sum += WEIGHT_M;  count++; }
    if (!L1) { sum += WEIGHT_L1; count++; }
    if (!L2) { sum += WEIGHT_L2; count++; }
    if (!R1) { sum += WEIGHT_R1; count++; }
    if (!R2) { sum += WEIGHT_R2; count++; }

    if (count == 0) 
    {
        return last_valid_pos;
    } 
    else 
    {
        last_valid_pos = sum / count;
        return last_valid_pos;
    }
}

void PID_Caculate(float setpoint, float current_position) {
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

    // 【核心修复3】判断是否全丢失：所有传感器都为1（高电平）表示都在白地上
    uint8_t all_lost = (M == 1 && L1 == 1 && L2 == 1 && R1 == 1 && R2 == 1) ? 1 : 0;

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

// 黑线丢失检测函数
// 返回1: 检测到黑线丢失（从有黑线变为无黑线）
// 返回0: 正常状态
uint8_t DetectLineLost(void)
{
    static uint8_t white_count = 0;
    static uint8_t black_count = 0;
    static uint8_t last_is_black = 0;
    
    // 判断当前是否在黑线上
    uint8_t current_is_black = 0;
    
    // 【核心逻辑】任意传感器看到黑线就认为还在黑线上
    if(M == 0 || L1 == 0 || L2 == 0 || R1 == 0 || R2 == 0) {
        current_is_black = 1;  // 还在黑线上
    } else {
        current_is_black = 0;  // 不在黑线上
    }
    
    // 状态机处理
    if(current_is_black == 0 && last_is_black == 1) {
        // 从有黑线→无黑线（可能正在丢失黑线）
        white_count++;
        black_count = 0;
        
        // 连续3个周期确认不在黑线上，才判断为真的丢失
        if(white_count >= 3) {
            white_count = 0;
            last_is_black = 0;
            return 1;  // 确认丢失黑线！
        }
    }
    else if(current_is_black == 1 && last_is_black == 0) {
        // 从无黑线→有黑线（重新找到黑线）
        black_count++;
        white_count = 0;
        
        if(black_count >= 2) {
            last_is_black = 1;  // 确认回到黑线上
            black_count = 0;
        }
    }
    else if(current_is_black == 1 && last_is_black == 1) {
        // 一直在黑线上
        black_count = 0;
        white_count = 0;
    }
    else if(current_is_black == 0 && last_is_black == 0) {
        // 一直不在黑线上
        white_count = 0;
        black_count = 0;
    }
    
    return 0;  // 没有丢失黑线
}
