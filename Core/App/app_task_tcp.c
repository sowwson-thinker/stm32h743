#include "main.h"
#include "myiic.h"
#include "pcf8574.h"
#include "lwip.h"
#include <stdio.h>

/* ===== 临时诊断计数（定位完删除）=====
 * 定义放在本文件（CubeMX 生成代码不会覆盖），
 * ethernetif.c 里用 extern 声明来引用这三个变量。 */
volatile uint32_t g_poll_cnt       = 0;   /* low_level_input 被调用次数 */
volatile uint32_t g_read_cnt       = 0;   /* 真正取到帧的次数 */
volatile uint32_t g_alloc_gate_cnt = 0;   /* 被 RxAllocStatus 闸门挡住的次数 */

void StartTcpCommandTask(void *argument)    /* LogTask / PressureControlTask ???? */
{
    (void)argument;

    for (;;)
    {
        printf("ETH poll=%u read=%u gate=%u\r\n",
               (unsigned int)g_poll_cnt,
               (unsigned int)g_read_cnt,
               (unsigned int)g_alloc_gate_cnt);

        osDelay(1000);   /* 1 秒一次即可 */
        //osDelay(10);
    }
}