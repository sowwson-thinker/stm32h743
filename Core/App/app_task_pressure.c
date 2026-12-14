#include "cmsis_os2.h"
#include "adc_pressure.h"

void StartPressureControlTask(void *argument)    /* LogTask / PressureControlTask ???? */
{
    (void)argument;
    Pressure_Init();
    Pressure_TaskEntry();
}