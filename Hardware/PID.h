#ifndef __PID_H
#define __PID_H

#include "stm32f10x.h"

// ==================== 8路传感器索引 ====================
#define SENSOR_L4   0   // x1 — 最左
#define SENSOR_L3   1   // x2
#define SENSOR_L2   2   // x3
#define SENSOR_L1   3   // x4
#define SENSOR_R1   4   // x5
#define SENSOR_R2   5   // x6
#define SENSOR_R3   6   // x7
#define SENSOR_R4   7   // x8 — 最右

// ==================== 8路传感器权重（对称分布） ====================
#define WEIGHT_L4   -105
#define WEIGHT_L3   -75
#define WEIGHT_L2   -45
#define WEIGHT_L1   -15
#define WEIGHT_R1    15
#define WEIGHT_R2    45
#define WEIGHT_R3    75
#define WEIGHT_R4    105

// ==================== 运动控制参数 ====================
#define BASE_SPEED         65          // 基础速度（PWM值）
#define TRACK_BASE_SPEED    65
#define MAX_SPEED           75
#define MIN_SPEED          -75
#define MAX_CORRECTION      100

// PID参数结构体
typedef struct {
    float Kp;           // 比例系数
    float Ki;           // 积分系数
    float Kd;           // 微分系数
    float SetPoint;     // 目标位置（通常为0，即中心）
    float last_error;   // 上一次误差
    float integral;     // 积分累加
} tPID;

// 函数声明
void PID_Init(void);
void Tracking_Init(void);
void PID_Caculate(float setpoint, float current_position);
float Tracking_Task(int16_t* Speed);
uint8_t DetectLineLost(void);
void Tracking_Reset(void);

#endif
