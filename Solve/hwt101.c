#include "hwt101.h"
#include "stm32f10x.h"
#include "Delay.h"
#include "Serial.h"   // 包含 UART1 相关函数声明

// 最新Yaw值（单位：度）
static volatile float latest_yaw = 0.0f;
volatile uint32_t hwt101_frame_count = 0;

// 解析角度帧 (TYPE=0x53)
static void ParseAngleFrame(uint8_t *frame)
{
    int16_t raw = (int16_t)((int16_t)frame[7] << 8) | frame[6];
    latest_yaw = (float)raw * 180.0f / 32768.0f;
}

// 发送写寄存器指令（使用UART1）
static void WriteReg(uint8_t reg, uint16_t data)
{
    uint8_t cmd[5] = {0xFF, 0xAA, reg, (uint8_t)(data & 0xFF), (uint8_t)((data >> 8) & 0xFF)};
    UART1_SendArray(cmd, 5);   // 需要 UART1_SendArray 函数
}

// 解锁
static void Unlock(void)
{
    WriteReg(0x69, 0xB588);
    Delay_ms(200);
}

// 保存设置
static void Save(void)
{
    WriteReg(0x00, 0x0000);
    Delay_ms(200);
}

// 手动零偏校准（根据手册，寄存器0xA6手动自校准）
void HWT101_Calibrate(void)
{
    Unlock();
    WriteReg(0xA6, 0x0001);   // 进入获取零偏模式
    Delay_ms(1000);            // 保持静止1秒
    WriteReg(0xA6, 0x0004);   // 退出获取零偏模式
    Delay_ms(200);
    Save();
}

// 初始化陀螺仪（设置接收回调）
void HWT101_Init(void)
{
    UART1_SetRxCallback(HWT101_ParseFrame);
}

// 获取Yaw
float HWT101_GetYaw(void)
{
    return latest_yaw;
}

// 解析帧（由UART1回调调用）
void HWT101_ParseFrame(uint8_t *frame, uint16_t len)
{
    if (len != 11) return;
    hwt101_frame_count++;
    if (frame[0] == 0x55 && frame[1] == 0x53) {
        ParseAngleFrame(frame);
    }
}
