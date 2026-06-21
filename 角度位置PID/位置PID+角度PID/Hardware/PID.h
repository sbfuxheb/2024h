#ifndef __PID_H
#define __PID_H

#include "stm32f10x.h"
#define BASE_SPEED         65          // 基础速度（PWM值）
#define M   GPIO_ReadInputDataBit(GPIOA, GPIO_Pin_2)   // 中间传感器
#define L1  GPIO_ReadInputDataBit(GPIOA, GPIO_Pin_3)   // 左1
#define L2  GPIO_ReadInputDataBit(GPIOA, GPIO_Pin_4)   // 左2
#define R1  GPIO_ReadInputDataBit(GPIOA, GPIO_Pin_5)   // 右1
#define R2  GPIO_ReadInputDataBit(GPIOB, GPIO_Pin_0)   // 右2

// PID参数结构体
typedef struct {
    float Kp;           // 比例系数
    float Ki;           // 积分系数
    float Kd;           // 微分系数
    float SetPoint;     // 目标位置（通常为0，即中心）
    float last_error;   // 上一次误差
    float integral;     // 积分累加
} tPID;

// 运动模式枚举
typedef enum {
    MODE_IDLE,          // 停车
    MODE_STRAIGHT,      // 直线行驶（航向锁定）
    MODE_TURNING,       // 转向指定角度
    MODE_TRACKING       // 循迹模式（自由控制，不干预）
} MotionMode;

// // 运动控制器结构体（对外不透明，用户只需传递指针）
// typedef struct MotionController MotionController;

// // 初始化运动控制器
// // base_speed: 基准速度 (0-99)
// // turn_kp, turn_ki, turn_kd: 角度PID参数
// // turn_output_limit: 角度PID输出限幅
// // turn_threshold: 转向完成阈值（度）
// MotionController* Motion_Init(int16_t base_speed,
//                               float turn_kp, float turn_ki, float turn_kd,
//                               float turn_output_limit, float turn_threshold);

// // 设置循迹模式下的速度生成回调（可选，如果循迹模式需要外部计算速度）
// void Motion_SetTrackingCallback(void (*callback)(int16_t* left, int16_t* right));

// // 启动直线行驶（锁定当前航向）
// void Motion_StartStraight(MotionController* mc, float current_yaw);

// // 启动直线行驶（锁定到指定目标航向）
// void Motion_StartStraightToTarget(MotionController* mc, float target_yaw);

// // 启动转向（相对角度，delta >0 逆时针）
// void Motion_StartTurnByDelta(MotionController* mc, float current_yaw, float delta);

// // 启动转向（绝对角度）
// void Motion_StartTurnToAngle(MotionController* mc, float target_yaw);

// // 切换到循迹模式（解除航向锁定）
// void Motion_StartTracking(MotionController* mc);

// // 切换到空闲模式（停车）
// void Motion_Stop(MotionController* mc);

// // 获取当前模式
// MotionMode Motion_GetMode(MotionController* mc);

// // 周期更新函数：输入当前航向角，输出左右轮速度（通过指针返回）
// // 返回1表示有状态变化（如转向完成），否则返回0
// uint8_t Motion_Update(MotionController* mc, float current_yaw, int16_t* left_speed, int16_t* right_speed);

void PID_Init(void);

// 红外传感器GPIO初始化
void Tracking_Init(void);

// 根据传感器状态返回当前位置
int16_t Find_Position(void);

// PID计算，输出修正量（全局变量OutSpeed）
void PID_Caculate(float setpoint, float current_position);

// 循迹任务：计算左右轮速度并通过指针返回，同时返回实际位置
float Tracking_Task(int16_t* Speed);

uint8_t DetectLineLost(void);

void Tracking_Reset(void);

#endif
