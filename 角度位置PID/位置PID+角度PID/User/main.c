#include "stm32f10x.h"
#include "Delay.h"
#include "LED.h"
#include "Timer.h"
#include "Key.h"
#include "Motor.h"
#include "PID.h"
#include <math.h>
#include "OLED.h"
#include "MPU6050.h"
#include "Angle_PID.h"
#include <stdint.h>
#include "Buzzer.h"
#include "Rotate.h"
#include "Task.h"
#include "Task1.h"




// ==================== LED闪烁计数器 ====================
static volatile uint16_t led_cnt = 0;

// 任务1的标志和目标角度

uint8_t current_task_id = 0;
static uint8_t last_task = 0;

// 全局变量
static float yaw;
volatile uint8_t LineFlag = 0;
int16_t Speed[2]={0};




volatile uint8_t pid_flag = 0;
volatile uint8_t led_timer_flag = 0;





volatile uint32_t My_T;




int main()
{
	NVIC_PriorityGroupConfig(NVIC_PriorityGroup_2);    
    OLED_Init();
	Key_Init();
	Buzzer_Init();
	LED_Init();
    PID_Init();
    Timer_Init();
    MPU6050_Init();
    MPU6050_Cal();  // 确保校准
    Motor_Init();
    Tracking_Init();
    AnglePID_Init(1.5f, 0.05f, 0.3f, 40.0f);  // 调整参数
    
    
    

    while(1)
    {
			OLED_ShowNum(0,0,Task_Progress,1,OLED_8X16);
			MPU6050_Refresh();
			yaw = MPU6050_GetYaw();
            OLED_ShowSignedNum(0,16,yaw,3,OLED_8X16);
			OLED_Update();
			Delay_ms(2);
				
            if (key_switch_flag) 
            {
                key_switch_flag = 0;
                Task_Progress++;
                if (Task_Progress > 4) Task_Progress = 0;
            }

            if (pid_flag == 1)
            {
                pid_flag = 0;
            
                
                // ***** 角度PID旋转更新 *****
                Rotate_Update();

                // 如果正在旋转，跳过速度PID，直接处理声光
                    if (Rotate_GetState() != ROTATE_RUNNING) 
                    {
                    
                            if (last_task != Task_Progress) {
                                if (Rotate_GetState() != ROTATE_IDLE) {
                                Rotate_Stop();
                                }
                                AnglePID_Disable();
                                Speed[0] = Speed[1] = 0;
                                Task_Init(Task_Progress);
                                LineFlag = 0;
                                LED_OFF();
                                Buzzer_OFF();
                                led_timer_flag = 0;
                                last_task = Task_Progress;
                                current_task_id = Task_Progress;
                            }



                            Task_Run(Task_Progress);
                            int16_t left_speed = Speed[0];
                            int16_t right_speed = Speed[1];			
                            Motor_SetPWM(left_speed, right_speed);				
                                
                    }
                        
            
    
        
                if (LineFlag == 1) {
                    LineFlag = 0;
                    LED_ON();
                    Buzzer_ON();
                    led_cnt = 0;
                    led_timer_flag = 1;
                }
            
            }
            
            
		
		
		
		
		
	}
}

		


// 定时器中断（原样保留）
void TIM1_UP_IRQHandler(void)
{
    if (TIM_GetITStatus(TIM1, TIM_IT_Update) == SET)
    {
		My_T++;
        Key_Scan();
        static uint8_t count5ms = 0;
        count5ms++;
		// 声光计时（每 5ms 递增一次）
       
        if (led_timer_flag) {
            led_cnt++;
            if (led_cnt >= 400) {
                LED_OFF();
                Buzzer_OFF();
                led_timer_flag = 0;
                led_cnt = 0;
                LineFlag = 0;
            }
        }

        if (count5ms >= 5) {
            count5ms = 0;
            pid_flag = 1;
        }
        TIM_ClearITPendingBit(TIM1, TIM_IT_Update);
    }
}


































































