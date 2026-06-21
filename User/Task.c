#include "stm32f10x.h"
#include "Task.h"
#include "Task1.h"
#include "Task2.h"
#include "Task3.h"


//================任务0：空闲停车==================
static void Task0_Run(void)
{ 

    Speed[0] = 0;
    Speed[1] = 0;

}


//初始化调度

void Task_Init(uint8_t id)
{
    switch(id)
    {

        case 1: Task1_Init(); break;
        case 2: Task2_Init(); break;
        case 3: Task3_Init(); break;
    }
}

void Task_Run(uint8_t id)
{
    switch(id)
    {
        case 0: Task0_Run(); break;
        case 1: Task1_Run(); break;
        case 2: Task2_Run(); break;
        case 3: Task3_Run(); break;
    }
}

void Task_Stop(uint8_t id)
{
    switch(id)
    {
        
        case 1: Task1_Stop(); break;
        case 2: Task2_Stop(); break;
        case 3: Task3_Stop(); break;
        default :
            Speed[0] = 0;
            Speed[1] = 0;
            break;



    }
}



