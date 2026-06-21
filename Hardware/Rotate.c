#include "Rotate.h"
#include "Angle_PID.h"
#include "Motor.h"
#include "MPU6050.h"

#define ROTATE_START_PWM       75
#define ROTATE_FAST_PWM        70
#define ROTATE_SLOW_PWM        65
#define ROTATE_BOOST_TICKS     16     /* 16 * 5 ms = 80 ms */
#define ROTATE_SLOW_ERROR      30.0f
#define ROTATE_STOP_ERROR       4.0f  /* 86 deg cut-off for a 90 deg turn */
#define ROTATE_NEAR_ERROR      10.0f
#define ROTATE_STALL_DELTA      0.15f
#define ROTATE_STALL_TICKS     30     /* 150 ms at a 5 ms update rate */
#define ROTATE_TIMEOUT_TICKS  600     /* 3 seconds at a 5 ms update rate */

static RotateState rotate_state = ROTATE_IDLE;
static float rotate_target = 0.0f;
static uint16_t rotate_tick = 0;
static uint16_t rotate_stall_tick = 0;
static float rotate_last_yaw = 0.0f;

static float NormalizeAngle(float angle)
{
    while (angle > 180.0f) angle -= 360.0f;
    while (angle < -180.0f) angle += 360.0f;
    return angle;
}

void Rotate_Start(float target_angle)
{
    Motor_SetPWM(0, 0);
    MPU6050_Refresh();
    rotate_last_yaw = MPU6050_GetYaw();

    rotate_target = NormalizeAngle(target_angle);
    rotate_tick = 0;
    rotate_stall_tick = 0;
    rotate_state = ROTATE_RUNNING;
    AnglePID_Disable();
}

void Rotate_Update(void)
{
    float current_yaw;
    float error;
    float abs_error;
    float yaw_delta;
    int16_t pwm;

    if (rotate_state != ROTATE_RUNNING) return;

    MPU6050_Refresh();
    current_yaw = MPU6050_GetYaw();
    error = AngleError(rotate_target, current_yaw);
    abs_error = (error >= 0.0f) ? error : -error;
    yaw_delta = AngleError(current_yaw, rotate_last_yaw);
    if (yaw_delta < 0.0f) yaw_delta = -yaw_delta;

    if (yaw_delta <= ROTATE_STALL_DELTA)
        rotate_stall_tick++;
    else
        rotate_stall_tick = 0;
    rotate_last_yaw = current_yaw;

    if (abs_error <= ROTATE_STOP_ERROR ||
        (abs_error <= ROTATE_NEAR_ERROR &&
         rotate_stall_tick >= ROTATE_STALL_TICKS) ||
        rotate_tick >= ROTATE_TIMEOUT_TICKS)
    {
        Motor_SetPWM(0, 0);
        rotate_state = ROTATE_DONE;
        return;
    }

    if (rotate_tick < ROTATE_BOOST_TICKS)
        pwm = ROTATE_START_PWM;
    else if (abs_error > ROTATE_SLOW_ERROR)
        pwm = ROTATE_FAST_PWM;
    else
        pwm = ROTATE_SLOW_PWM;

    /* Measured on this chassis: positive yaw is a physical left turn. */
    if (error > 0.0f)
        Motor_SetPWM(pwm, -pwm);
    else
        Motor_SetPWM(-pwm, pwm);

    rotate_tick++;
}

RotateState Rotate_GetState(void)
{
    return rotate_state;
}

void Rotate_Stop(void)
{
    Motor_SetPWM(0, 0);
    rotate_state = ROTATE_IDLE;
    rotate_tick = 0;
    rotate_stall_tick = 0;
}
