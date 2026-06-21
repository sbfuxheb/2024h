#ifndef __BSP_USART_H_
#define __BSP_USART_H_

#include "stm32f10x.h"
#include "app_usart2.h"

/* USART2 — 8路红外循迹模块通信 (PA2-TX, PA3-RX, 115200-8N1) */
void USART2_init(u32 baudrate);
void USART2_Send_U8(uint8_t ch);
void USART2_Send_ArrayU8(uint8_t *BufferPtr, uint16_t Length);
void USART2_IRQHandler(void);

#endif
