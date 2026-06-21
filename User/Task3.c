#include "Task3.h"
#include "Task.h"
#include "PID.h"
#include "Angle_PID.h"
#include "Rotate.h"
#include "MPU6050.h"
#include "app_usart2.h"

#define TASK3_DIAGONAL_DEG       42.7f
#define TASK3_A_C_BIAS_DEG        0.0f
#define TASK3_B_D_BIAS_DEG       5.0f
#define TASK3_BRIDGE_SPEED       68
#define TASK3_LAUNCH_PWM         75
#define TASK3_LAUNCH_TICKS       20    /* 100 ms at 5 ms */
#define TASK3_LINE_CONFIRM        3
#define TASK3_BRIDGE_TIMEOUT   1000  /* 5 seconds at 5 ms */
#define TASK3_C_STOP_TICKS        40  /* 200 ms before alignment */
#define TASK3_C_SETTLE_TICKS      20  /* 100 ms after alignment */
#define TASK3_C_ALIGN_SHORT_DEG    40.0f /* Rotate 12 deg less at C */
#define TASK3_D_ADVANCE_TICKS      5  /* Move 150 ms past first D detection */
#define TASK3_D_STOP_TICKS         40  /* Stop 200 ms before alignment */
#define TASK3_D_SETTLE_TICKS       20  /* Stop 100 ms before tracking */
#define TASK3_D_ALIGN_SHORT_DEG    40.0f

typedef enum {
    T3_ROTATE_A_TO_C = 0,
    T3_CROSS_A_C,
    T3_STOP_AT_C,
    T3_ROTATE_AT_C,
    T3_SETTLE_AT_C,
    T3_FOLLOW_C_B,
    T3_ROTATE_AT_B,
    T3_CROSS_B_D,
    T3_ADVANCE_AT_D,
    T3_STOP_AT_D,
    T3_ROTATE_AT_D,
    T3_SETTLE_AT_D,
    T3_FOLLOW_D_A,
    T3_FINISHED,
    T3_ERROR
} Task3State;

static Task3State state;
static float yaw_at_a;
static float motion_heading;
static uint8_t white_count;
static uint8_t black_count;
static uint8_t bridge_on_white;
static uint16_t bridge_ticks;
static uint16_t settle_ticks;

static float NormalizeAngle(float angle)
{
    while (angle > 180.0f) angle -= 360.0f;
    while (angle < -180.0f) angle += 360.0f;
    return angle;
}

static uint8_t AnySensorOnBlack(void)
{
    uint8_t i;
    for (i = 0; i < 8; i++)
    {
        if (IR_Data_number[i] == 0) return 1;
    }
    return 0;
}

static uint8_t FollowUntilLineEnd(void)
{
    Tracking_Task(Speed);

    if (AnySensorOnBlack())
    {
        white_count = 0;
    }
    else if (++white_count >= TASK3_LINE_CONFIRM)
    {
        white_count = 0;
        Speed[0] = Speed[1] = 0;
        return 1;
    }

    return 0;
}

static void BridgeBegin(float heading)
{
    motion_heading = NormalizeAngle(heading);
    bridge_on_white = 0;
    white_count = 0;
    black_count = 0;
    bridge_ticks = 0;
    AnglePID_ResetIntegral();
    AnglePID_Enable();
}

/* Leave the old endpoint first, then accept three consecutive black samples. */
static uint8_t BridgeRun(void)
{
    float yaw;

    MPU6050_Refresh();
    yaw = MPU6050_GetYaw();

    if (bridge_ticks < TASK3_LAUNCH_TICKS)
    {
        /* Overcome the large static-friction dead zone of both motors. */
        Speed[0] = TASK3_LAUNCH_PWM;
        Speed[1] = TASK3_LAUNCH_PWM;
    }
    else
    {
        AnglePID_Process(yaw, motion_heading, TASK3_BRIDGE_SPEED,
                         &Speed[0], &Speed[1]);
    }

    if (!bridge_on_white)
    {
        if (!AnySensorOnBlack())
        {
            if (++white_count >= TASK3_LINE_CONFIRM)
            {
                bridge_on_white = 1;
                white_count = 0;
            }
        }
        else
        {
            white_count = 0;
        }
    }
    else if (AnySensorOnBlack())
    {
        if (++black_count >= TASK3_LINE_CONFIRM)
        {
            black_count = 0;
            Speed[0] = Speed[1] = 0;
            return 1;
        }
    }
    else
    {
        black_count = 0;
    }

    bridge_ticks++;
    return 0;
}

void Task3_Init(void)
{
    Rotate_Stop();
    AnglePID_Disable();
    Tracking_Reset();

    MPU6050_Refresh();
    yaw_at_a = MPU6050_GetYaw();

    white_count = 0;
    black_count = 0;
    bridge_on_white = 0;
    bridge_ticks = 0;
    settle_ticks = 0;
    Speed[0] = Speed[1] = 0;

    /* A points toward B.  A->C is about 39 degrees to the right. */
    motion_heading = NormalizeAngle(yaw_at_a - TASK3_DIAGONAL_DEG
                                    + TASK3_A_C_BIAS_DEG);
    Rotate_Start(motion_heading);
    state = T3_ROTATE_A_TO_C;
}

void Task3_Run(void)
{
    switch (state)
    {
        case T3_ROTATE_A_TO_C:
            Speed[0] = Speed[1] = 0;
            Rotate_Update();
            if (Rotate_GetState() == ROTATE_DONE)
            {
                Rotate_Stop();
                BridgeBegin(motion_heading);
                state = T3_CROSS_A_C;
            }
            break;

        case T3_CROSS_A_C:
            if (BridgeRun())
            {
                AnglePID_Disable();
                Speed[0] = Speed[1] = 0;
                settle_ticks = 0;
                state = T3_STOP_AT_C;
            }
            else if (bridge_ticks >= TASK3_BRIDGE_TIMEOUT)
            {
                state = T3_ERROR;
            }
            break;

        case T3_STOP_AT_C:
            Speed[0] = Speed[1] = 0;
            if (++settle_ticks >= TASK3_C_STOP_TICKS)
            {
                settle_ticks = 0;
                /* Keep a small diagonal component so the sensors stay on C. */
                motion_heading = NormalizeAngle(yaw_at_a
                                                - TASK3_C_ALIGN_SHORT_DEG);
                Rotate_Start(motion_heading);
                state = T3_ROTATE_AT_C;
            }
            break;

        case T3_ROTATE_AT_C:
            Speed[0] = Speed[1] = 0;
            Rotate_Update();
            if (Rotate_GetState() == ROTATE_DONE)
            {
                Rotate_Stop();
                settle_ticks = 0;
                state = T3_SETTLE_AT_C;
            }
            break;

        case T3_SETTLE_AT_C:
            Speed[0] = Speed[1] = 0;
            if (++settle_ticks >= TASK3_C_SETTLE_TICKS)
            {
                Tracking_Reset();
                white_count = 0;
                state = T3_FOLLOW_C_B;
            }
            break;

        case T3_FOLLOW_C_B:
            if (FollowUntilLineEnd())
            {
                motion_heading = NormalizeAngle(yaw_at_a
                                      - (180.0f - TASK3_DIAGONAL_DEG)
                                      + TASK3_B_D_BIAS_DEG);
                Rotate_Start(motion_heading);
                state = T3_ROTATE_AT_B;
            }
            break;

        case T3_ROTATE_AT_B:
            Speed[0] = Speed[1] = 0;
            Rotate_Update();
            if (Rotate_GetState() == ROTATE_DONE)
            {
                Rotate_Stop();
                BridgeBegin(motion_heading);
                state = T3_CROSS_B_D;
            }
            break;

        case T3_CROSS_B_D:
            if (BridgeRun())
            {
                settle_ticks = 0;
                state = T3_ADVANCE_AT_D;
            }
            else if (bridge_ticks >= TASK3_BRIDGE_TIMEOUT)
            {
                state = T3_ERROR;
            }
            break;

        case T3_ADVANCE_AT_D:
        {
            float yaw;
            MPU6050_Refresh();
            yaw = MPU6050_GetYaw();
            AnglePID_Process(yaw, motion_heading, TASK3_BRIDGE_SPEED,
                             &Speed[0], &Speed[1]);

            if (++settle_ticks >= TASK3_D_ADVANCE_TICKS)
            {
                Speed[0] = Speed[1] = 0;
                AnglePID_Disable();
                settle_ticks = 0;
                state = T3_STOP_AT_D;
            }
            break;
        }

        case T3_STOP_AT_D:
            Speed[0] = Speed[1] = 0;
            if (++settle_ticks >= TASK3_D_STOP_TICKS)
            {
                settle_ticks = 0;
                motion_heading = NormalizeAngle(yaw_at_a + 180.0f
                                                + TASK3_D_ALIGN_SHORT_DEG);
                Rotate_Start(motion_heading);
                state = T3_ROTATE_AT_D;
            }
            break;

        case T3_ROTATE_AT_D:
            Speed[0] = Speed[1] = 0;
            Rotate_Update();
            if (Rotate_GetState() == ROTATE_DONE)
            {
                Rotate_Stop();
                settle_ticks = 0;
                state = T3_SETTLE_AT_D;
            }
            break;

        case T3_SETTLE_AT_D:
            Speed[0] = Speed[1] = 0;
            if (++settle_ticks >= TASK3_D_SETTLE_TICKS)
            {
                Tracking_Reset();
                white_count = 0;
                state = T3_FOLLOW_D_A;
            }
            break;

        case T3_FOLLOW_D_A:
            if (FollowUntilLineEnd())
            {
                Speed[0] = Speed[1] = 0;
                LineFlag = 1;
                state = T3_FINISHED;
            }
            break;

        case T3_FINISHED:
        case T3_ERROR:
        default:
            AnglePID_Disable();
            Rotate_Stop();
            Speed[0] = Speed[1] = 0;
            break;
    }
}

void Task3_Stop(void)
{
    Rotate_Stop();
    AnglePID_Disable();
    state = T3_FINISHED;
    Speed[0] = Speed[1] = 0;
}
