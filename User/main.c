#include "stm32f10x.h"
#include "Delay.h"
#include "Serial.h"
#include "bsp_usart.h"
#include "app_usart2.h"
#include "Motor.h"
#include "PID.h"
#include "Timer.h"
#include "Key.h"
#include "Task.h"
#include "OLED.h"
#include "MPU6050.h"
#include "Angle_PID.h"
#include "Rotate.h"
#include "LED.h"
#include "Buzzer.h"

// ==================== 全局变量 ====================
volatile uint8_t LineFlag = 0;
int16_t Speed[2] = {0};
volatile uint8_t pid_flag = 0;
volatile uint32_t My_T = 0;
static uint32_t last_oled_tick = 0;
static uint8_t alert_active = 0;
static uint32_t alert_end_tick = 0;

// ==================== 主函数 ====================
int main(void)
{
    NVIC_PriorityGroupConfig(NVIC_PriorityGroup_2);
    Key_Init();
    Timer_Init();

    OLED_Init();
    LED_Init();
    Buzzer_Init();
    // ========== 传感器初始化（USART2 → 8路循迹模块） ==========
    Serial_Init();              // USART1 → PC 调试串口
    USART2_init(115200);        // USART2 → 传感器（PA2=TX, PA3=RX）
    Delay_ms(500);
    send_control_data(0, 0, 1); // 切到数字模式：$0,0,1#

    // ========== 硬件初始化 ==========
    Motor_Init();               // 电机 PWM + 方向引脚
    PID_Init();                 // PID 参数初始化
    Tracking_Init();            // 循迹状态复位
    MPU6050_Init();

    Motor_SetPWM(0, 0);
    OLED_Clear();
    OLED_ShowString(0,0,"GYRO WARMUP",OLED_8X16);
    OLED_ShowString(0,16,"KEEP STILL",OLED_8X16);
    OLED_Update();
    Delay_ms(2000);             // 预热后再校准，缩短总启动时间

    OLED_Clear();
    OLED_ShowString(0,0,"GYRO CAL",OLED_8X16);
    OLED_ShowString(0,16,"KEEP STILL",OLED_8X16);
    OLED_Update();
    MPU6050_Cal();              // 300次采样，总启动等待约5秒
    MPU6050_Refresh();
    (void)MPU6050_GetYaw();     // 校准后建立新的积分时间基准
    AnglePID_Init(1.5f, 0.05f, 0.3f, 40.0f);

    // ========== 任务初始化 ==========
    Task_Init(0);               // 任务 0 = 空闲停车

    Serial_Printf("Line Tracking Started!\r\n");

    while (1)
    {
        if (My_T - last_oled_tick >= 100)
        {
            last_oled_tick = My_T;
            OLED_ShowString(0,0,"Task_Progress",OLED_8X16);
            OLED_ShowNum(0,16,Task_Progress,2,OLED_8X16);
            MPU6050_Refresh();
            OLED_ShowString(0,32,"Yaw:",OLED_8X16);
            OLED_ShowSignedNum(40,32,(int32_t)MPU6050_GetYaw(),4,OLED_8X16);
            OLED_UpdateArea(0, 0, 104, 48);
        }

        if (alert_active && (int32_t)(My_T - alert_end_tick) >= 0)
        {
            alert_active = 0;
            LED_OFF();
            Buzzer_OFF();
        }

        // ===== 消费传感器数据（中断中收到完整帧后置标志） =====
        if (g_new_package_flag)
        {
            g_new_package_flag = 0;
            Deal_Usart_Data();          // 解析 → IR_Data_number[0~7]
        }

        // ===== PID 控制周期（25ms，由 TIM1 中断置 pid_flag） =====
        if (pid_flag == 1)
        {
            pid_flag = 0;

            // 按键任务切换
            if (key_switch_flag)
            {
                key_switch_flag = 0;
                Task_Stop(Task_Progress);
                Task_Progress++;
                if (Task_Progress > 3) Task_Progress = 0;
                Task_Init(Task_Progress);
                Speed[0] = Speed[1] = 0;
                LineFlag = 0;
                alert_active = 0;
                LED_OFF();
                Buzzer_OFF();
            }

            // 运行当前任务
            Task_Run(Task_Progress);
            if (Rotate_GetState() != ROTATE_RUNNING)
            {
                Motor_SetPWM(Speed[0], Speed[1]);
            }

            if (LineFlag)
            {
                LineFlag = 0;
                LED_ON();
                Buzzer_ON();
                alert_active = 1;
                alert_end_tick = My_T + 1000;
            }
        }
    }
}

// ==================== 定时器中断（1ms 周期） ====================
// 每 5 次中断（5ms）触发一次控制计算
void TIM1_UP_IRQHandler(void)
{
    if (TIM_GetITStatus(TIM1, TIM_IT_Update) == SET)
    {
        My_T++;
        Key_Scan();
        static uint8_t count5ms = 0;
        count5ms++;

        if (count5ms >= 5)
        {
            count5ms = 0;
            pid_flag = 1;
        }
        TIM_ClearITPendingBit(TIM1, TIM_IT_Update);
    }
}






































































































