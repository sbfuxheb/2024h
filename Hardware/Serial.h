#ifndef __SERIAL_H
#define __SERIAL_H

#include <stdio.h>
#include <stdarg.h>

/**
 * @brief 初始化串口1（非阻塞DMA发送模式）
 * @note  使用DMA1_Channel4 + 环形缓冲区，发送不阻塞主循环
 */
void Serial_Init(void);

/**
 * @brief 非阻塞打印函数，支持printf格式
 * @param format 格式化字符串
 * @param ...    可变参数
 * @note  数据放入环形缓冲区后立即返回，若缓冲区满则丢弃新数据
 */
void Serial_Printf(char *format, ...);

/**
 * @brief 获取接收标志（是否有新数据）
 * @retval 1: 有新数据，0: 无新数据
 */
uint8_t Serial_GetRxFlag(void);
void UART1_SendByte(uint8_t data);
void UART1_SendArray(uint8_t *data, uint16_t len);
/**
 * @brief 获取接收到的数据（需在Serial_GetRxFlag返回1后调用）
 * @retval 接收到的字节
 */
uint8_t Serial_GetRxData(void);
void UART1_SetRxCallback(void (*callback)(uint8_t*, uint16_t));
#define DEBUG_BUF_SIZE 32
#endif
