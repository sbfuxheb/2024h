#include "Rotate.h"
#include "Angle_PID.h"
#include "Motor.h"
#include "MPU6050.h"
#include <math.h>

#define ROTATE_TIMEOUT_MAX  (1000 / 5)    // 3秒超时保护
#define ROTATION_COMPENSATION_TASK2  1.0f   // 单位：度，根据实际调试调整
#define M_PI 3.1415926f


static RotateState rotate_state = ROTATE_IDLE;
static float rotate_target = 0.0f;
static uint16_t rotate_timeout_cnt = 0;   // 超时计数（5ms 为单位）


// 旋转控制参数（可调）
static float rotate_continuous_angle = 0.0f;   // 连续虚拟角度（弧度）
static float rotate_last_raw_angle = 0.0f;     // 上一次原始角度（弧度）



void Rotate_Start(float target_angle)
{
    rotate_target = target_angle;
    rotate_state = ROTATE_RUNNING;
    rotate_timeout_cnt = 0;
    
    // 初始化连续角度跟踪
	MPU6050_Refresh();
    float raw_rad = MPU6050_GetYaw() * M_PI / 180.0f;
    rotate_continuous_angle = raw_rad;
    rotate_last_raw_angle = raw_rad;
    
    
    // 复位积分，避免之前积分影响
    AnglePID_ResetIntegral();
    AnglePID_Enable();   // 启用角度PID
}

void Rotate_Update(void)
{
    if (rotate_state != ROTATE_RUNNING) return;
    MPU6050_Refresh();
    // 获取当前原始角度（弧度）
    float raw_rad = MPU6050_GetYaw() * M_PI / 180.0f;
   
    // 计算角度增量（处理边界跳变）
    float delta = raw_rad - rotate_last_raw_angle;
    // 将增量归一化到 [-π, π]
    if (delta > M_PI) delta -= 2.0f * M_PI;
    if (delta < -M_PI) delta += 2.0f * M_PI;
    
    // 更新连续角度（累加增量）
    rotate_continuous_angle += delta;
    
    // 保存本次原始角度，供下一周期使用
    rotate_last_raw_angle = raw_rad;
    
    // 计算连续角度对应的度数（用于PID输入）
    float current_deg = rotate_continuous_angle * 180.0f / M_PI;
    
    
   
	
     float error_deg = rotate_target - current_deg;
    // 结束条件：旋转到位退出
    if ( rotate_timeout_cnt >= ROTATE_TIMEOUT_MAX) {
        Motor_SetPWM(0, 0);
        rotate_state = ROTATE_DONE;
        AnglePID_Disable();   // 旋转完成，关闭角度PID
        return;
    }
	
	if (fabs(error_deg) < 2.0f) {
            Motor_SetPWM(0, 0);
            rotate_state = ROTATE_DONE;
            AnglePID_Disable();
            return;
						} 

    // 调用角度PID（使用连续角度）
    int16_t speed_left, speed_right;
    AnglePID_Process(current_deg, rotate_target, 50, &speed_left, &speed_right);
    Motor_SetPWM(speed_left, speed_right);

    rotate_timeout_cnt++;

}
    
RotateState Rotate_GetState(void) 
{ 
     return rotate_state; 
} 
  
void Rotate_Stop(void) 
{ 
     Motor_SetPWM(0, 0); 
     AnglePID_Disable(); 
     rotate_state = ROTATE_IDLE; 
} 








