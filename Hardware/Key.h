#ifndef __KEY_H
#define __KEY_H

#include "stm32f10x.h"

void Key_Init(void);
void Key_Scan(void);

// 任务进度（0~4），volatile 确保编译器不优化
extern volatile uint8_t Task_Progress;
// 按键切换请求标志（在主循环中处理）
extern volatile uint8_t key_switch_flag;

#endif
