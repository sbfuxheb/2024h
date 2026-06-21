#include "stm32f10x.h"                  // Device header

void PWM_Init(void)
{
    // 1. 开启时钟（TIM2=APB1，GPIOA=APB2）
    RCC_APB1PeriphClockCmd(RCC_APB1Periph_TIM2, ENABLE);
    RCC_APB2PeriphClockCmd(RCC_APB2Periph_GPIOA, ENABLE);
    
    // 2. 配置GPIO（复用推挽输出，PA0=CH1、PA1=CH2）
    GPIO_InitTypeDef GPIO_InitStructure;
    GPIO_InitStructure.GPIO_Mode = GPIO_Mode_AF_PP;      // 复用推挽（PWM输出必须）
    GPIO_InitStructure.GPIO_Pin = GPIO_Pin_0 | GPIO_Pin_1;// 双通道控制两侧轮子
    GPIO_InitStructure.GPIO_Speed = GPIO_Speed_50MHz;    // 50MHz足够驱动电机
    GPIO_Init(GPIOA, &GPIO_InitStructure);
    
    // 3. 配置定时器时钟源（内部时钟，默认即可）
    TIM_InternalClockConfig(TIM2);
    
    // 4. 配置时基参数（PWM频率=20kHz）
    TIM_TimeBaseInitTypeDef TIM_TimeBaseInitStructure;
    TIM_TimeBaseInitStructure.TIM_ClockDivision = TIM_CKD_DIV1;
    TIM_TimeBaseInitStructure.TIM_CounterMode = TIM_CounterMode_Up;
    TIM_TimeBaseInitStructure.TIM_Period = 99;	        // ARR=99（0~99对应0~100%占空比）
    TIM_TimeBaseInitStructure.TIM_Prescaler = 35;	        // PSC=35（72MHz/36=2MHz）
    // 删去冗余的RepetitionCounter参数
    TIM_TimeBaseInit(TIM2, &TIM_TimeBaseInitStructure);
    
    // 5. 配置PWM输出模式（CH1+CH2）
    TIM_OCInitTypeDef TIM_OCInitStructure;
    TIM_OCStructInit(&TIM_OCInitStructure);              // 初始化默认参数
    TIM_OCInitStructure.TIM_OCMode = TIM_OCMode_PWM1;    // PWM模式1（常用）
    TIM_OCInitStructure.TIM_OCPolarity = TIM_OCPolarity_High; // 高电平有效
    TIM_OCInitStructure.TIM_OutputState = TIM_OutputState_Enable; // 使能输出
    TIM_OCInitStructure.TIM_Pulse = 0;	                // 初始占空比0（电机停止）
    
    TIM_OC1Init(TIM2, &TIM_OCInitStructure);             // 初始化CH1（PA0）
    TIM_OC2Init(TIM2, &TIM_OCInitStructure);             // 补充初始化CH2（PA1）
    
    // 6. 使能定时器（PWM开始输出）
    TIM_Cmd(TIM2, ENABLE);
}

// 设置CH1（PA0）的占空比（0~99对应0~100%）
void PWM_SetCompare1(uint16_t Compare)
{
    TIM_SetCompare1(TIM2, Compare);
}

// 设置CH2（PA1）的占空比（0~99对应0~100%）
void PWM_SetCompare2(uint16_t Compare)
{
    TIM_SetCompare2(TIM2, Compare);
}
