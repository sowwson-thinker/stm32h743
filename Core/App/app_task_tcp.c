#include "cmsis_os2.h"

void StartTcpCommandTask(void *argument)    /* LogTask / PressureControlTask ???? */
{
    (void)argument;
    for (;;)
    {
        osDelay(10);
    }
}