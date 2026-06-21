#ifndef __ROTATE_H__
#define __ROTATE_H__

#include "stm32f10x.h"

typedef enum {
    ROTATE_IDLE,
    ROTATE_RUNNING,
    ROTATE_DONE
} RotateState;

void Rotate_Start(float target_angle);
void Rotate_Update(void);
RotateState Rotate_GetState(void);
void Rotate_Stop(void);


#endif



