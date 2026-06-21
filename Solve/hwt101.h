#ifndef __HWT101_H
#define __HWT101_H

#include <stdint.h>

// 初始化HWT101（包含UART3初始化和零偏校准）
void HWT101_Init(void);

// 获取最新Yaw角度（单位：度）
float HWT101_GetYaw(void);

// 手动执行零偏校准（需保持静止）
void HWT101_Calibrate(void);

// 由UART3回调调用，解析一帧数据
void HWT101_ParseFrame(uint8_t *frame, uint16_t len);

#endif
