#ifndef __ANGLE_PID_H
#define __ANGLE_PID_H

#include "stm32f10x.h"

// ==================== 角度PID参数定义 ====================
#define ANGLE_DERIVATIVE_LIMIT 55.0f   // 微分项最大允许值
#define MAX_ANGLE_OUTPUT      50.0f    // 角度PID最大输出
#define MAX_OUT_CHANGE        40.0f    // 输出变化率限制

// 角度PID初始化参数
extern void AnglePID_Init(float Kp, float Ki, float Kd, float output_limit);
extern void AnglePID_Enable(void);
extern void AnglePID_Disable(void);
extern void AnglePID_Process(float current_angle, float target_angle, 
                            int16_t base_speed, int16_t *speed_left, int16_t *speed_right);
extern void AnglePID_ResetIntegral(void);
extern float AngleError(float target, float current);

#endif
