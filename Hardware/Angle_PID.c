#include "Angle_PID.h"
#include <math.h>
#include "MPU6050.h"

// 角度PID静态变量
static float angle_Kp = 1.5f;
static float angle_Ki = 0.05f;
static float angle_Kd = 0.3f;
static float angle_output_limit = 40.0f;
static float angle_integral = 0.0f;
static float angle_last_error = 0.0f;
static uint8_t angle_enabled = 0;       
static float angle_last_derivative = 0.0f;
static float angle_last_output = 0.0f;

// 初始化角度PID参数
void AnglePID_Init(float Kp, float Ki, float Kd, float output_limit)
{
    angle_Kp = Kp;
    angle_Ki = Ki;
    angle_Kd = Kd;
    angle_output_limit = output_limit;
    angle_integral = 0.0f;
    angle_last_error = 0.0f;
    angle_last_output = 0.0f;
    angle_enabled = 0;   
}

// 使能角度PID
void AnglePID_Enable(void)
{
    angle_enabled = 1;
    angle_integral = 0.0f;
    angle_last_error = 0.0f;
    angle_last_derivative = 0.0f;
    angle_last_output = 0.0f;
}

// 失能角度PID
void AnglePID_Disable(void)
{
    angle_enabled = 0;
    angle_last_output = 0.0f;
}

// 角度PID处理函数
void AnglePID_Process(float current_angle, float target_angle, 
                     int16_t base_speed, int16_t *speed_left, int16_t *speed_right)
{
    if (!angle_enabled) {
        *speed_left = base_speed;
        *speed_right = base_speed;
        return;
    }

    // 1. 误差计算与边界处理
    float error = AngleError(target_angle, current_angle);

    // 2. 积分项（带死区）
    if (fabs(error) > 1.0f) {
        angle_integral += error;
        if (angle_integral > 100.0f) angle_integral = 100.0f;
        if (angle_integral < -100.0f) angle_integral = -100.0f;
    }

    // 3. 微分项计算（带低通滤波）
    float derivative = error - angle_last_error;
    
    // 低通滤波
    derivative = 0.6f * angle_last_derivative + 0.4f * derivative;
    angle_last_derivative = derivative;

    // 微分限幅
    if (derivative > ANGLE_DERIVATIVE_LIMIT) derivative = ANGLE_DERIVATIVE_LIMIT;
    if (derivative < -ANGLE_DERIVATIVE_LIMIT) derivative = -ANGLE_DERIVATIVE_LIMIT;

    // 4. PID 输出
    float out = angle_Kp * error + angle_Ki * angle_integral + angle_Kd * derivative;

    // 5. 输出变化率限制
    float out_change = out - angle_last_output;
    if (out_change > MAX_OUT_CHANGE) out = angle_last_output + MAX_OUT_CHANGE;
    if (out_change < -MAX_OUT_CHANGE) out = angle_last_output - MAX_OUT_CHANGE;
    angle_last_output = out;

    // 6. 输出限幅
    if (out > angle_output_limit) out = angle_output_limit;
    if (out < -angle_output_limit) out = -angle_output_limit;

    // 7. 更新上次误差
    angle_last_error = error;

    // 8. 计算左右轮速度
    *speed_left  = base_speed + (int16_t)(out + 0.5f);
    *speed_right = base_speed - (int16_t)(out + 0.5f);

    // 9. 限幅到安全范围
    if (*speed_left > 75) *speed_left = 75;
    if (*speed_left < -75) *speed_left = -75;
    if (*speed_right > 75) *speed_right = 75;
    if (*speed_right < -75) *speed_right = -75;
}

// 重置积分项
void AnglePID_ResetIntegral(void)
{
    angle_integral = 0.0f;
    angle_last_error = 0.0f;
    angle_last_derivative = 0.0f;
    angle_last_output = 0.0f;
}

// 角度误差计算函数
float AngleError(float target, float current) {
    float diff = target - current;
    // 将差值归一化到 [-180, 180]
    while (diff > 180.0f) diff -= 360.0f;
    while (diff < -180.0f) diff += 360.0f;
    return diff;
}
