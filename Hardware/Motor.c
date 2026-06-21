#include "stm32f10x.h"                  // Device header
#include "PWM.h"

void Motor_Init(void)
{
    RCC_APB2PeriphClockCmd(RCC_APB2Periph_GPIOB, ENABLE);
	
    GPIO_InitTypeDef GPIO_InitStructure;
    GPIO_InitStructure.GPIO_Mode = GPIO_Mode_Out_PP;
    GPIO_InitStructure.GPIO_Pin = GPIO_Pin_12 | GPIO_Pin_13|GPIO_Pin_14| GPIO_Pin_15;
    GPIO_InitStructure.GPIO_Speed = GPIO_Speed_50MHz;
    GPIO_Init(GPIOB, &GPIO_InitStructure);
	
    // 新增：初始化方向引脚为停止状态（避免上电瞬间电机窜动）
    GPIO_ResetBits(GPIOB, GPIO_Pin_12 | GPIO_Pin_13 | GPIO_Pin_14 | GPIO_Pin_15);
	
    PWM_Init();
	
}

void Motor_SetPWM(int8_t PWML,int8_t PWMR)
{
    // 第一步：限幅，确保PWM值在0~99之间（匹配ARR=99）
    if(PWML > 99) PWML = 99;
    if(PWML < -99) PWML = -99;
    if(PWMR > 99) PWMR = 99;
    if(PWMR < -99) PWMR = -99;
	
    // 左电机方向+PWM
    if (PWML >= 0)
    {
		GPIO_SetBits(GPIOB, GPIO_Pin_12);
        GPIO_ResetBits(GPIOB, GPIO_Pin_13);
        PWM_SetCompare1(PWML); // 取绝对值（0~99） 
    }
    else // PWML < 0
    {
        GPIO_ResetBits(GPIOB, GPIO_Pin_12);
        GPIO_SetBits(GPIOB, GPIO_Pin_13);
        PWM_SetCompare1(-PWML); // 正值直接传（0~99）
    }
	
    // 右电机方向+PWM
    if (PWMR >= 0)
    {
        GPIO_ResetBits(GPIOB, GPIO_Pin_14);
        GPIO_SetBits(GPIOB, GPIO_Pin_15);
        PWM_SetCompare2(PWMR);
    }
    else // PWMR < 0
    {
        GPIO_SetBits(GPIOB, GPIO_Pin_14);
        GPIO_ResetBits(GPIOB, GPIO_Pin_15);
        PWM_SetCompare2(-PWMR);
    }
}


