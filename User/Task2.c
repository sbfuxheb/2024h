#include "Task2.h"
#include "Task.h"
#include "PID.h"
#include "Angle_PID.h"
#include "Rotate.h"
#include "MPU6050.h"
#include "app_usart2.h"

#define LINE_CONFIRM_TICKS       3
#define BRIDGE_SPEED            58
#define BRIDGE_TIMEOUT_TICKS   800   /* 4 seconds at 5 ms */
#define BRIDGE_INWARD_BIAS_DEG  15.0f /* Positive yaw is a physical left turn */
#define BRIDGE_B_TO_A_TURN_DEG  25.0f /* Forced inward correction at B */

typedef enum {
    T2_FOLLOW_A_D = 0,
    T2_ROTATE_AT_D,
    T2_CROSS_D_C,
    T2_FOLLOW_C_B,
    T2_ROTATE_AT_B,
    T2_CROSS_B_A,
    T2_FINISHED,
    T2_ERROR
} Task2State;

static Task2State state;
static float yaw_at_a;
static float bridge_heading;
static uint8_t white_count;
static uint8_t black_count;
static uint8_t bridge_on_white;
static uint16_t bridge_ticks;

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
    else if (++white_count >= LINE_CONFIRM_TICKS)
    {
        white_count = 0;
        Speed[0] = 0;
        Speed[1] = 0;
        return 1;
    }

    return 0;
}

static void BridgeBegin(float heading)
{
    bridge_heading = NormalizeAngle(heading);
    bridge_on_white = 0;
    white_count = 0;
    black_count = 0;
    bridge_ticks = 0;
    AnglePID_ResetIntegral();
    AnglePID_Enable();
}

/* Returns 1 only after leaving the old endpoint and finding the next line. */
static uint8_t BridgeRun(void)
{
    float yaw;

    MPU6050_Refresh();
    yaw = MPU6050_GetYaw();
    AnglePID_Process(yaw, bridge_heading, BRIDGE_SPEED,
                     &Speed[0], &Speed[1]);

    if (!bridge_on_white)
    {
        if (!AnySensorOnBlack())
        {
            if (++white_count >= LINE_CONFIRM_TICKS)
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
        if (++black_count >= LINE_CONFIRM_TICKS)
        {
            black_count = 0;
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

void Task2_Init(void)
{
    Rotate_Stop();
    AnglePID_Disable();
    Tracking_Reset();

    MPU6050_Refresh();
    yaw_at_a = MPU6050_GetYaw();

    state = T2_FOLLOW_A_D;
    white_count = 0;
    black_count = 0;
    bridge_on_white = 0;
    bridge_ticks = 0;
    Speed[0] = 0;
    Speed[1] = 0;
}

void Task2_Run(void)
{
    switch (state)
    {
        case T2_FOLLOW_A_D:
            if (FollowUntilLineEnd())
            {
                /*
                 * Aim 6 degrees toward the inside of the field.  This makes
                 * the car intersect the right arc instead of relying on the
                 * narrow C endpoint being exactly aligned.
                 */
                bridge_heading = NormalizeAngle(yaw_at_a + 180.0f
                                                + BRIDGE_INWARD_BIAS_DEG);
                Rotate_Start(bridge_heading);
                state = T2_ROTATE_AT_D;
            }
            break;

        case T2_ROTATE_AT_D:
            Speed[0] = Speed[1] = 0;
            Rotate_Update();
            if (Rotate_GetState() == ROTATE_DONE)
            {
                Rotate_Stop();
                BridgeBegin(bridge_heading);
                state = T2_CROSS_D_C;
            }
            break;

        case T2_CROSS_D_C:
            if (BridgeRun())
            {
                AnglePID_Disable();
                Tracking_Reset();
                white_count = 0;
                state = T2_FOLLOW_C_B;
            }
            else if (bridge_ticks >= BRIDGE_TIMEOUT_TICKS)
            {
                state = T2_ERROR;
            }
            break;

        case T2_FOLLOW_C_B:
            if (FollowUntilLineEnd())
            {
                /*
                 * Force a visible left correction from the actual arrival
                 * heading.  This is more tolerant of the variable tangent
                 * direction produced by line tracking at B.
                 */
                MPU6050_Refresh();
                bridge_heading = NormalizeAngle(MPU6050_GetYaw()
                                                + BRIDGE_B_TO_A_TURN_DEG);
                Rotate_Start(bridge_heading);
                state = T2_ROTATE_AT_B;
            }
            break;

        case T2_ROTATE_AT_B:
            Speed[0] = Speed[1] = 0;
            Rotate_Update();
            if (Rotate_GetState() == ROTATE_DONE)
            {
                Rotate_Stop();
                BridgeBegin(bridge_heading);
                state = T2_CROSS_B_A;
            }
            break;

        case T2_CROSS_B_A:
            if (BridgeRun())
            {
                AnglePID_Disable();
                Speed[0] = Speed[1] = 0;
                LineFlag = 1;
                state = T2_FINISHED;
            }
            else if (bridge_ticks >= BRIDGE_TIMEOUT_TICKS)
            {
                state = T2_ERROR;
            }
            break;

        case T2_FINISHED:
        case T2_ERROR:
        default:
            AnglePID_Disable();
            Speed[0] = Speed[1] = 0;
            break;
    }
}

void Task2_Stop(void)
{
    Rotate_Stop();
    AnglePID_Disable();
    state = T2_FINISHED;
    Speed[0] = Speed[1] = 0;
}
