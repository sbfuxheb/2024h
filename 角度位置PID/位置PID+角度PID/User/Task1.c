#include "Task1.h"
#include "Task.h"
#include "PID.h"
#include "Delay.h"





static uint8_t flag1 = 0;


void Task1_Init(void) 
{ 
        flag1 = 0;



}

void Task1_Run(void) 
{ 

    if(flag1 == 0)
    {
        flag1 = 1;
    }
    else if(flag1 == 1)
    {
        Tracking_Task(Speed);
        Delay_ms(5);
        if(DetectLineLost())
        {
            Speed[0] = 0;
            Speed[1] = 0;
            LineFlag = 1;
            flag1 = 2;


        }
    
    
    }

}


void Task1_Stop(void)
{
    flag1 = 0;
    Speed[0] = 0;
    Speed[1] = 0;



}


















