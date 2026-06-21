/*
 * MPU6050 yaw direction + differential-drive rotation test.
 *
 * Usage in Keil:
 *   1. Temporarily exclude User/main.c from build.
 *   2. Add this file to the project and rebuild/download.
 *   3. Keep the car stationary during MPU6050_Cal().
 *   4. Put the car on the floor with space around it, then press PA11 once.
 *
 * The car first applies a short start boost and then uses asymmetric PWM.
 * Observe the physical rotation direction and record the signed Delta value.
 */

#include "stm32f10x.h"
#include "Delay.h"
#include "Key.h"
#include "Motor.h"
#include "MPU6050.h"
#include "OLED.h"
#include "Serial.h"
#include "Timer.h"

#define START_RIGHT_PWM       75
#define START_LEFT_PWM        75
#define START_BOOST_MS        80

#define ROTATE_RIGHT_PWM      70  
#define ROTATE_LEFT_PWM       70
#define SLOW_RIGHT_PWM        60
#define SLOW_LEFT_PWM         60
#define SLOW_START_DEG        60.0f
#define TEST_TARGET_DEG       90.0f
#define TEST_STOP_DEG         86.0f
#define TEST_TIMEOUT_MS       3000

/*
 * These symbols normally live in User/main.c.  Other project modules still
 * reference them even though the normal main file is excluded for this test.
 */
volatile uint8_t LineFlag = 0;
volatile uint32_t My_T = 0;
int16_t Speed[2] = {0, 0};

static float NormalizeDelta(float delta)
{
    if (delta > 180.0f)  delta -= 360.0f;
    if (delta < -180.0f) delta += 360.0f;
    return delta;
}

static void ShowReady(float yaw)
{
    OLED_Clear();
    OLED_ShowString(0, 0, "ROTATE TEST", OLED_8X16);
    OLED_ShowString(0, 16, "Press PA11", OLED_8X16);
    OLED_ShowString(0, 32, "Yaw:", OLED_8X16);
    OLED_ShowSignedNum(40, 32, (int32_t)yaw, 4, OLED_8X16);
    OLED_Update();
}

int main(void)
{
    float start_yaw;
    float last_yaw;
    float current_yaw;
    float continuous_delta;
    uint16_t elapsed_ms;
    uint8_t slow_mode;

    NVIC_PriorityGroupConfig(NVIC_PriorityGroup_2);

    Key_Init();
    Timer_Init();
    Motor_Init();
    OLED_Init();
    Serial_Init();
    MPU6050_Init();

    Motor_SetPWM(0, 0);

    OLED_Clear();
    OLED_ShowString(0, 0, "KEEP STILL", OLED_8X16);
    OLED_ShowString(0, 16, "Calibrating...", OLED_8X16);
    OLED_Update();
    Delay_ms(500);
    MPU6050_Cal();

    MPU6050_Refresh();
    current_yaw = MPU6050_GetYaw();
    ShowReady(current_yaw);

    while (1)
    {
        /* Key_Scan needs a roughly 1 ms polling interval for debouncing. */
        Key_Scan();

        if (key_switch_flag)
        {
            key_switch_flag = 0;

            MPU6050_Refresh();
            start_yaw = MPU6050_GetYaw();
            last_yaw = start_yaw;
            continuous_delta = 0.0f;
            slow_mode = 0;

            OLED_Clear();
            OLED_ShowString(0, 0, "RUNNING", OLED_8X16);
            OLED_ShowString(0, 16, "Target:-90", OLED_8X16);
            OLED_Update();

            /* Start boost, then switch to the steady rotation PWM. */
            Motor_SetPWM(-START_LEFT_PWM, START_RIGHT_PWM);

            for (elapsed_ms = 0; elapsed_ms < TEST_TIMEOUT_MS; elapsed_ms++)
            {
                if (elapsed_ms == START_BOOST_MS)
                {
                    Motor_SetPWM(-ROTATE_LEFT_PWM, ROTATE_RIGHT_PWM);
                }

                MPU6050_Refresh();
                current_yaw = MPU6050_GetYaw();
                continuous_delta += NormalizeDelta(current_yaw - last_yaw);
                last_yaw = current_yaw;

                if (!slow_mode && continuous_delta <= -SLOW_START_DEG)
                {
                    Motor_SetPWM(-SLOW_LEFT_PWM, SLOW_RIGHT_PWM);
                    slow_mode = 1;
                }

                /* Stop slightly early to compensate for chassis inertia. */
                if (continuous_delta <= -TEST_STOP_DEG)
                {
                    break;
                }

                Delay_ms(1);
            }

            Motor_SetPWM(0, 0);
            Delay_ms(200);
            MPU6050_Refresh();
            current_yaw = MPU6050_GetYaw();
            continuous_delta += NormalizeDelta(current_yaw - last_yaw);

            OLED_Clear();
            OLED_ShowString(0, 0, "TEST DONE", OLED_8X16);
            OLED_ShowString(0, 16, "Start:", OLED_8X16);
            OLED_ShowSignedNum(48, 16, (int32_t)start_yaw, 4, OLED_8X16);
            OLED_ShowString(0, 32, "End:", OLED_8X16);
            OLED_ShowSignedNum(40, 32, (int32_t)current_yaw, 4, OLED_8X16);
            OLED_ShowString(0, 48, "Delta:", OLED_8X16);
            OLED_ShowSignedNum(48, 48, (int32_t)continuous_delta, 4, OLED_8X16);
            OLED_Update();

            Serial_Printf("ROTATE TEST: PWM L=+%d R=-%d, start=%.2f, end=%.2f, delta=%.2f\r\n",
                          ROTATE_LEFT_PWM, ROTATE_RIGHT_PWM, start_yaw, current_yaw,
                          continuous_delta);

            /* Release the key before another test can start. */
            Delay_ms(500);
        }

        Delay_ms(1);
    }
}

/* 1 ms timebase required by MPU6050_GetYaw(). */
void TIM1_UP_IRQHandler(void)
{
    if (TIM_GetITStatus(TIM1, TIM_IT_Update) == SET)
    {
        My_T++;
        TIM_ClearITPendingBit(TIM1, TIM_IT_Update);
    }
}
