/*
 * bsp_usart.c  —  纯净版，仅保留 USART2（红外传感器通信）
 *
 * 引脚：PA2(TX) → 传感器 RX
 *       PA3(RX) ← 传感器 TX
 * 波特率：115200, 8N1
 * 中断：USART2 接收中断（抢占优先级 1）
 */
#include "bsp_usart.h"

/*===========================================================================
 * USART2 初始化
 *===========================================================================*/
void USART2_init(u32 baudrate)
{
    GPIO_InitTypeDef GPIO_InitStructure;
    USART_InitTypeDef USART_InitStructure;
    NVIC_InitTypeDef NVIC_InitStructure;

    /* 开时钟 */
    RCC_APB1PeriphClockCmd(RCC_APB1Periph_USART2, ENABLE);
    RCC_APB2PeriphClockCmd(RCC_APB2Periph_GPIOA, ENABLE);

    /* PA2 = USART2_TX (复用推挽输出) */
    GPIO_InitStructure.GPIO_Pin = GPIO_Pin_2;
    GPIO_InitStructure.GPIO_Mode = GPIO_Mode_AF_PP;
    GPIO_InitStructure.GPIO_Speed = GPIO_Speed_50MHz;
    GPIO_Init(GPIOA, &GPIO_InitStructure);

    /* PA3 = USART2_RX (浮空输入) */
    GPIO_InitStructure.GPIO_Pin = GPIO_Pin_3;
    GPIO_InitStructure.GPIO_Mode = GPIO_Mode_IN_FLOATING;
    GPIO_Init(GPIOA, &GPIO_InitStructure);

    /* NVIC 中断优先级 */
    NVIC_InitStructure.NVIC_IRQChannel = USART2_IRQn;
    NVIC_InitStructure.NVIC_IRQChannelPreemptionPriority = 1;
    NVIC_InitStructure.NVIC_IRQChannelSubPriority = 1;
    NVIC_InitStructure.NVIC_IRQChannelCmd = ENABLE;
    NVIC_Init(&NVIC_InitStructure);

    /* USART 参数：115200-8N1 */
    USART_InitStructure.USART_BaudRate = baudrate;
    USART_InitStructure.USART_WordLength = USART_WordLength_8b;
    USART_InitStructure.USART_StopBits = USART_StopBits_1;
    USART_InitStructure.USART_Parity = USART_Parity_No;
    USART_InitStructure.USART_HardwareFlowControl = USART_HardwareFlowControl_None;
    USART_InitStructure.USART_Mode = USART_Mode_Rx | USART_Mode_Tx;
    USART_Init(USART2, &USART_InitStructure);

    /* 开接收中断 */
    USART_ITConfig(USART2, USART_IT_RXNE, ENABLE);
    USART_Cmd(USART2, ENABLE);
}

/*===========================================================================
 * USART2 发送单字节
 *===========================================================================*/
void USART2_Send_U8(uint8_t ch)
{
    while (USART_GetFlagStatus(USART2, USART_FLAG_TXE) == RESET)
        ;
    USART_SendData(USART2, ch);
}

/*===========================================================================
 * USART2 发送字符串
 *===========================================================================*/
void USART2_Send_ArrayU8(uint8_t *BufferPtr, uint16_t Length)
{
    while (Length--)
    {
        USART2_Send_U8(*BufferPtr);
        BufferPtr++;
    }
}

/*===========================================================================
 * USART2 接收中断（每收到一个字节 → 喂给协议解析层）
 *
 * 注意：此中断函数名 USART2_IRQHandler 与启动文件中的向量表同名。
 * 如果你的项目已有 USART2 中断，请在此处合并或重定向。
 *===========================================================================*/
void USART2_IRQHandler(void)
{
    uint8_t Rx2_Temp;
    if (USART_GetITStatus(USART2, USART_IT_RXNE) != RESET)
    {
        USART_ClearITPendingBit(USART2, USART_IT_RXNE);
        Rx2_Temp = USART_ReceiveData(USART2);
        Deal_IR_Usart(Rx2_Temp);   /* 协议解析（定义在 app_usart2.c） */
    }
}
