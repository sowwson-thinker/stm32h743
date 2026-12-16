#include "main.h"
#include "myiic.h"
#include "pcf8574.h"
#include "lwip.h"

void StartTcpCommandTask(void *argument)    /* LogTask / PressureControlTask ???? */
{
    (void)argument;

    for (;;)
    {
        osDelay(10);
    }
}