#ifndef  __TASK_H__
#define  __TASK_H__

#include <stdint.h>


extern int16_t Speed[2];
extern volatile uint8_t LineFlag;

void Task_Init(uint8_t task_id);
void Task_Run(uint8_t task_id);
void Task_Stop(uint8_t task_id);



#endif
