#include "stm32f10x.h"
#include "Delay.h"

// 按键引脚定义（PA11，高电平有效）
#define KEY_PIN     GPIO_Pin_11
#define KEY_PORT    GPIOA
#define KEY_PRESS   (GPIO_ReadInputDataBit(KEY_PORT, KEY_PIN) == 1)  // 按下为高电平

#define KEY_DEBOUNCE_TIME   20

typedef enum {
    KEY_STATE_IDLE,
    KEY_STATE_PRESSED,
    KEY_STATE_CONFIRM,
    KEY_STATE_RELEASE
} KeyState;

static KeyState key_state = KEY_STATE_IDLE;
static uint16_t press_cnt = 0;

volatile uint8_t Task_Progress = 0;
volatile uint8_t key_switch_flag = 0;

void Key_Init(void) {
    RCC_APB2PeriphClockCmd(RCC_APB2Periph_GPIOA, ENABLE);
    GPIO_InitTypeDef GPIO_InitStructure;
    GPIO_InitStructure.GPIO_Mode = GPIO_Mode_IPD;       // 下拉输入，未按下为低电平，按下为高电平
    GPIO_InitStructure.GPIO_Pin = KEY_PIN;
    GPIO_InitStructure.GPIO_Speed = GPIO_Speed_50MHz;
    GPIO_Init(KEY_PORT, &GPIO_InitStructure);
}

void Key_Scan(void) {
    switch (key_state) {
        case KEY_STATE_IDLE:
            if (KEY_PRESS) {
                key_state = KEY_STATE_PRESSED;
                press_cnt = 1;
            }
            break;

        case KEY_STATE_PRESSED:
            if (KEY_PRESS) {
                press_cnt++;
                if (press_cnt >= KEY_DEBOUNCE_TIME) {
                    key_state = KEY_STATE_CONFIRM;
                    key_switch_flag = 1;   // 通知主循环切换任务
                }
            } else {
                key_state = KEY_STATE_IDLE;
            }
            break;

        case KEY_STATE_CONFIRM:
            if (!KEY_PRESS) {
                key_state = KEY_STATE_IDLE;
            }
            break;

        default:
            key_state = KEY_STATE_IDLE;
            break;
    }
}
