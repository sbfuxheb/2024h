#ifndef __APP_USART2_H_
#define __APP_USART2_H_

#include <stdlib.h>
#include <string.h>
#include "stm32f10x.h"

/*===========================================================================
 * 配置
 *===========================================================================*/
#define IR_Num  8   /* 8路探头 */

/*===========================================================================
 * 全局变量（在 app_usart2.c 中定义，外部引用）
 *===========================================================================*/
extern u8   IR_Data_number[];   /* 数字值（0/1），下标 0~7 对应 x1~x8 */
extern u16  IR_Data_Anglo[];    /* 模拟值（0~4096），下标 0~7 对应 x1~x8 */
extern u8   g_Amode_Data;       /* 1=传感器在发模拟值 */
extern u8   g_Dmode_Data;       /* 1=传感器在发数字值 */
extern volatile u8   g_new_package_flag; /* 1=收到完整一帧数据，主循环消费后清0 */
extern u8   new_package[];      /* 原始帧数据缓冲区，供外部读取 */

/*===========================================================================
 * 函数接口
 *===========================================================================*/
void Deal_IR_Usart(u8 rxtemp);       /* USART2 中断中逐字节调用 */
void Deal_Usart_Data(void);          /* 解析数字值 → IR_Data_number[] */
void Deal_Usart_AData(void);         /* 解析模拟值 → IR_Data_Anglo[]  */
void send_control_data(u8 adjust, u8 aData, u8 dData);  /* 发命令给传感器 */

#endif
