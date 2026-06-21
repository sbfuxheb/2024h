#include "stm32f10x.h"
#include <stdarg.h>
#include <stdio.h>
#include <string.h>

#define TX_BUF_SIZE 512
// 在 Serial.c 开头添加
volatile uint32_t uart1_byte_count = 0;
static uint8_t rx1_buffer[11];
static uint8_t rx1_index = 0;
static uint8_t rx1_state = 0;
static void (*rx1_callback)(uint8_t*, uint16_t) = NULL;

void UART1_SetRxCallback(void (*callback)(uint8_t*, uint16_t))
{
    rx1_callback = callback;
}
typedef struct {
    uint8_t buf[TX_BUF_SIZE];
    volatile uint16_t head;
    volatile uint16_t tail;
    volatile uint8_t dma_busy;
    uint16_t dma_len;
} RingBuffer;

static RingBuffer tx_ring = {0};

// 内部函数声明
static void StartDMA_Transmit(void);
static uint16_t RingBuffer_DataCount(void);

// 写入字节（满则丢弃，绝不阻塞）
static void RingBuffer_Write(uint8_t data)
{
    uint16_t next_head = (tx_ring.head + 1) % TX_BUF_SIZE;
    if (next_head == tx_ring.tail) {
        return;  // 缓冲区满，丢弃数据
    }
    tx_ring.buf[tx_ring.head] = data;
    tx_ring.head = next_head;
}

static uint16_t RingBuffer_DataCount(void)
{
    if (tx_ring.head >= tx_ring.tail)
        return tx_ring.head - tx_ring.tail;
    else
        return TX_BUF_SIZE - tx_ring.tail + tx_ring.head;
}

static void StartDMA_Transmit(void)
{
    if (tx_ring.dma_busy) return;
    uint16_t cnt = RingBuffer_DataCount();
    if (cnt == 0) return;

    uint16_t contiguous;
    if (tx_ring.head >= tx_ring.tail) {
        contiguous = tx_ring.head - tx_ring.tail;
    } else {
        contiguous = TX_BUF_SIZE - tx_ring.tail;
    }
    if (contiguous == 0) return;

    tx_ring.dma_len = contiguous;
    DMA1_Channel4->CMAR = (uint32_t)&tx_ring.buf[tx_ring.tail];
    DMA1_Channel4->CNDTR = contiguous;
    tx_ring.dma_busy = 1;

    DMA_ClearFlag(DMA1_FLAG_TC4);
    DMA_Cmd(DMA1_Channel4, ENABLE);
}

void Serial_Init(void)
{
    // 1. 使能必要的时钟（仅 USART1、GPIOA、DMA1）
    RCC_APB2PeriphClockCmd(RCC_APB2Periph_USART1 | RCC_APB2Periph_GPIOA, ENABLE);
    RCC_AHBPeriphClockCmd(RCC_AHBPeriph_DMA1, ENABLE);

    // 2. 配置 PA9(TX) 为复用推挽输出
    GPIO_InitTypeDef GPIO_InitStructure;
    GPIO_InitStructure.GPIO_Pin = GPIO_Pin_9;
    GPIO_InitStructure.GPIO_Mode = GPIO_Mode_AF_PP;
    GPIO_InitStructure.GPIO_Speed = GPIO_Speed_50MHz;
    GPIO_Init(GPIOA, &GPIO_InitStructure);

    // 3. 配置 PA10(RX) 为上拉输入（如需接收）
    GPIO_InitStructure.GPIO_Pin = GPIO_Pin_10;
    GPIO_InitStructure.GPIO_Mode = GPIO_Mode_IPU;
    GPIO_Init(GPIOA, &GPIO_InitStructure);

    // 4. USART 基本配置（115200-8-N-1）
    USART_InitTypeDef USART_InitStructure;
    USART_InitStructure.USART_BaudRate = 115200;
    USART_InitStructure.USART_WordLength = USART_WordLength_8b;
    USART_InitStructure.USART_StopBits = USART_StopBits_1;
    USART_InitStructure.USART_Parity = USART_Parity_No;
    USART_InitStructure.USART_HardwareFlowControl = USART_HardwareFlowControl_None;
    USART_InitStructure.USART_Mode = USART_Mode_Tx | USART_Mode_Rx;
    USART_Init(USART1, &USART_InitStructure);

    // 5. 使能 USART1 的 DMA 发送请求
    USART_DMACmd(USART1, USART_DMAReq_Tx, ENABLE);

    // 6. DMA 配置（DMA1_Channel4）
    DMA_InitTypeDef DMA_InitStructure;
    DMA_InitStructure.DMA_PeripheralBaseAddr = (uint32_t)&USART1->DR;
    DMA_InitStructure.DMA_MemoryBaseAddr = (uint32_t)tx_ring.buf;   // 临时地址
    DMA_InitStructure.DMA_DIR = DMA_DIR_PeripheralDST;
    DMA_InitStructure.DMA_BufferSize = 0;
    DMA_InitStructure.DMA_PeripheralInc = DMA_PeripheralInc_Disable;
    DMA_InitStructure.DMA_MemoryInc = DMA_MemoryInc_Enable;
    DMA_InitStructure.DMA_PeripheralDataSize = DMA_PeripheralDataSize_Byte;
    DMA_InitStructure.DMA_MemoryDataSize = DMA_MemoryDataSize_Byte;
    DMA_InitStructure.DMA_Mode = DMA_Mode_Normal;
    DMA_InitStructure.DMA_Priority = DMA_Priority_Medium;
    DMA_InitStructure.DMA_M2M = DMA_M2M_Disable;
    DMA_Init(DMA1_Channel4, &DMA_InitStructure);

    // 7. 使能 DMA 传输完成中断
    DMA_ITConfig(DMA1_Channel4, DMA_IT_TC, ENABLE);

    // 8. 配置 DMA 中断优先级（必须低于 TIM1，TIM1 为 0，DMA 设为 1）
    NVIC_InitTypeDef NVIC_InitStructure;
    NVIC_InitStructure.NVIC_IRQChannel = DMA1_Channel4_IRQn;
    NVIC_InitStructure.NVIC_IRQChannelCmd = ENABLE;
    NVIC_InitStructure.NVIC_IRQChannelPreemptionPriority = 1;  // 低于 TIM1
    NVIC_InitStructure.NVIC_IRQChannelSubPriority = 1;
    NVIC_Init(&NVIC_InitStructure);
	USART_ITConfig(USART1, USART_IT_RXNE, ENABLE);

    // 配置 USART1 中断优先级
   
    NVIC_InitStructure.NVIC_IRQChannel = USART1_IRQn;
    NVIC_InitStructure.NVIC_IRQChannelPreemptionPriority = 1;  // 与 DMA 相同或略低
    NVIC_InitStructure.NVIC_IRQChannelSubPriority = 1;
    NVIC_InitStructure.NVIC_IRQChannelCmd = ENABLE;
    NVIC_Init(&NVIC_InitStructure);

    // 使能 USART1
    USART_Cmd(USART1, ENABLE);
    // 9. 使能 USART1
    USART_Cmd(USART1, ENABLE);

    // 10. 初始化环形缓冲区指针
    tx_ring.head = tx_ring.tail = 0;
    tx_ring.dma_busy = 0;
}

void Serial_Printf(char *format, ...)
{
    char buffer[100];
    va_list arg;
    va_start(arg, format);
    vsnprintf(buffer, sizeof(buffer), format, arg);
    va_end(arg);

    for (char *p = buffer; *p; p++) {
        RingBuffer_Write((uint8_t)*p);
    }
    StartDMA_Transmit();
}

void DMA1_Channel4_IRQHandler(void)
{
    if (DMA_GetITStatus(DMA1_IT_TC4)) {
        DMA_ClearITPendingBit(DMA1_IT_TC4);
        DMA_Cmd(DMA1_Channel4, DISABLE);
        tx_ring.tail = (tx_ring.tail + tx_ring.dma_len) % TX_BUF_SIZE;
        tx_ring.dma_busy = 0;
        if (RingBuffer_DataCount() > 0) {
            StartDMA_Transmit();
        }
    }
}

// 接收部分（如需接收，请确保在 Serial_Init 中使能了接收中断）
static uint8_t Serial_RxData;
static uint8_t Serial_RxFlag;

uint8_t Serial_GetRxFlag(void)
{
    if (Serial_RxFlag) {
        Serial_RxFlag = 0;
        return 1;
    }
    return 0;
}

uint8_t Serial_GetRxData(void)
{
    return Serial_RxData;
}

void UART1_SendByte(uint8_t data)
{
    while (USART_GetFlagStatus(USART1, USART_FLAG_TXE) == RESET);
    USART_SendData(USART1, data);
}

void UART1_SendArray(uint8_t *data, uint16_t len)
{
    for (uint16_t i = 0; i < len; i++)
        UART1_SendByte(data[i]);
}

#define DEBUG_BUF_SIZE 32
static uint8_t debug_buffer[DEBUG_BUF_SIZE];
static uint8_t debug_index = 0;
static uint8_t debug_ready = 0; // 当缓冲区满时置1，或每收到一个字节就更新
void USART1_IRQHandler(void)
{
     if (USART_GetITStatus(USART1, USART_IT_RXNE) == SET) {
        uint8_t data = USART_ReceiveData(USART1);
        uart1_byte_count++;   // 已有的字节计数

        // 临时打印每个字节的十六进制值（注意：可能产生大量数据，但有助于诊断）
//        Serial_Printf("%02X ", data);

        // 帧同步状态机（用于陀螺仪数据）
        if (rx1_state == 0) {
            // 空闲状态，等待帧头 0x55
            if (data == 0x55) {
                rx1_buffer[0] = data;
                rx1_index = 1;
                rx1_state = 1;
            }
        } else {
            // 接收状态，填充缓冲区
            rx1_buffer[rx1_index++] = data;

            // 收满一帧（11字节）
            if (rx1_index >= 11) {
                // 计算校验和（前10字节之和）
                uint8_t sum = 0;
                for (int i = 0; i < 10; i++) {
                    sum += rx1_buffer[i];
                }
                // 校验通过
                if (sum == rx1_buffer[10]) {
                    if (rx1_callback) {
                        rx1_callback(rx1_buffer, 11);
                    }
                }
                // 无论校验结果如何，重置状态机
                rx1_state = 0;
                rx1_index = 0;
            }
        }
    }
}
