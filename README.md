# 8路红外循迹模块驱动（STM32F103）通过串口测试红外模块读取

## 文件清单

| 文件 | 说明 |
|------|------|
| `bsp_usart.c` | USART2 驱动（PA2-TX, PA3-RX, 115200-8N1） |
| `bsp_usart.h` | USART2 驱动头文件 |
| `app_usart2.c` | 协议解析核心 — 组帧、数字/模拟值提取 |
| `app_usart2.h` | 协议解析头文件 |

## 使用步骤

### 1. 把这 4 个文件加入你的 Keil 工程

### 2. 在你的 `main.c` 中包含

```c
#include "bsp_usart.h"     // USART2 初始化 & 收发
#include "app_usart2.h"    // 红外协议解析 & 数据变量
```

### 3. 初始化

```c
USART2_init(115200);                  // PA2=TX, PA3=RX

// 首次使用：校准（之后只在换场地/高度时重新校）
send_control_data(1, 0, 0);          // "$1,0,0#" — 进入校准
delay_ms(5000);                       // 放黑白交界，按模块按键

// 正常模式
send_control_data(0, 0, 1);          // "$0,0,1#" — 只要数字值
// 或 send_control_data(0, 1, 0);    // 只要模拟值
// 或 send_control_data(0, 1, 1);    // 两个都要
```

### 4. 主循环读数据

```c
extern u8  IR_Data_number[];          // 数字值（0或1）
extern u16 IR_Data_Anglo[];           // 模拟值（0~4096）
extern u8  g_new_package_flag;        // 新帧标志
extern u8  g_Dmode_Data;              // 数字模式使能
extern u8  g_Amode_Data;              // 模拟模式使能

while (1)
{
    if (g_new_package_flag == 1)
    {
        g_new_package_flag = 0;

        if (g_Dmode_Data == 1)
        {
            Deal_Usart_Data();
            // IR_Data_number[0~7] 已更新
        }
        if (g_Amode_Data == 1)
        {
            Deal_Usart_AData();
            // IR_Data_Anglo[0~7] 已更新
        }

        // ---- 你的控制逻辑 ----
        if (IR_Data_number[3]==1 && IR_Data_number[4]==1)
            ; // 直行
        else if (IR_Data_number[2]==1)
            ; // 右转
        else if (IR_Data_number[5]==1)
            ; // 左转
    }
}
```

### 5. 确保中断向量链接正确

`USART2_IRQHandler` 在 `bsp_usart.c` 中实现，启动文件（`startup_stm32f10x_*.s`）会自动链接同名函数。如果报重复定义，删掉 `stm32f10x_it.c` 里的空壳 `USART2_IRQHandler`。

## 硬件接线

```
STM32 PA2 (TX) ──→ 传感器 RX
STM32 PA3 (RX) ←── 传感器 TX
STM32 GND      ──── 传感器 GND
传感器 VCC     ──── 5V（或模块要求的电压）
```

## 波特率

**115200-8N1**（如需修改，调用 `USART2_init(你的波特率)`）

## 协议速查

| 命令 | 含义 |
|------|------|
| `$1,0,0#` | 进入校准（需按模块按键） |
| `$0,0,1#` | 请求数字值上报 |
| `$0,1,0#` | 请求模拟值上报 |
| `$0,1,1#` | 请求数字+模拟值 |
