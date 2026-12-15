#include "main.h"
#include "myiic.h"
#include "pcf8574.h"
#include "lwip.h"

void StartTcpCommandTask(void *argument)    /* LogTask / PressureControlTask ???? */
{
    (void)argument;
    pcf8574_write_bit(7, 0);   /* P7 拉低, YT8512C 低电平复位 */
    osDelay(100);
    pcf8574_write_bit(7, 1);   /* 释放复位 */
    osDelay(100);
    MX_LWIP_Init();                          /* CubeMX 生成的 LwIP 初始化，保持只调一次 */
    for (;;)
    {
        osDelay(10);
    }
}