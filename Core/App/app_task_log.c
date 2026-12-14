#include "cmsis_os2.h"
#include "adc_pressure.h"
void StartLogTask(void *argument)    /* LogTask / PressureControlTask ???? */
{
    (void)argument;
    for (;;)
    {
        /*printf("[PRESS] %ld mN, slope %ld mN/ms, flags 0x%04X\r\n",
               (long)g_pressure.i32Pressure_mN,
               (long)g_pressure.i32Slope_mN_ms,
               (unsigned)g_pressure.u16Flags);*/
        osDelay(500);
    }
}