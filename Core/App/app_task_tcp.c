#include "main.h"
#include "myiic.h"
#include "pcf8574.h"
#include "lwip.h"
#include "tcp_server_c.h"
#include <stdio.h>
#include <stdint.h>

/* ================= 临时诊断计数（定位完删除）=================
 * 定义放本文件（CubeMX 生成代码不会覆盖），ethernetif.c 里用 extern 引用。
 * 若 ethernetif.c 已还原成模板原样（不再引用），这三个定义可整段删除。 */
volatile uint32_t g_poll_cnt       = 0;   /* low_level_input 被调用次数 */
volatile uint32_t g_read_cnt       = 0;   /* 真正取到帧的次数 */
volatile uint32_t g_alloc_gate_cnt = 0;   /* 被 RxAllocStatus 挡住的次数 */
/* =========================================================== */

/* 本任务内是否初始化 LwIP：main.c 已调用 MX_LWIP_Init 时保持 0，避免重复初始化 */
#define TCP_TASK_INIT_LWIP    0

/* 单帧最多打印的字节数：0 = 不限制。
 * printf 每个字符都走 fputc 轮询 USART1，115200 下约 87us/字符，
 * 长帧打印会成为主要耗时，用上限截断更稳。 */
#define TCP_RX_DUMP_MAX       128

/* 单帧接收缓冲：放静态区，避免 512 字节挤占任务栈 */
static uint8_t s_rx_frame[512];

/* 串口打印收到的数据：偏移 + 十六进制 + ASCII 三栏 hexdump */
static void tcp_dump_rx(const uint8_t *buf, int len)
{
    int i;
    int shown = len;

#if (TCP_RX_DUMP_MAX > 0)
    if (shown > TCP_RX_DUMP_MAX)
    {
        shown = TCP_RX_DUMP_MAX;
    }
#endif

    printf("<< RX %d byte(s)%s\r\n", len,
           (shown < len) ? " (truncated)" : "");

    for (i = 0; i < shown; i += 16)
    {
        int j;
        printf("%04X  ", (unsigned int)i);
        for (j = 0; j < 16; j++)
        {
            if ((i + j) < shown)
            {
                printf("%02X ", (unsigned int)buf[i + j]);
            }
            else
            {
                printf("   ");
            }
        }
        printf(" |");
        for (j = 0; (j < 16) && ((i + j) < shown); j++)
        {
            uint8_t c = buf[i + j];
            printf("%c", ((c >= 0x20u) && (c < 0x7Fu)) ? (char)c : '.');
        }
        printf("|\r\n");
    }
}

void StartTcpCommandTask(void *argument)
{
    (void)argument;
#if 0
    for (;;)
    {
        printf("ETH poll=%u read=%u gate=%u\r\n",
               (unsigned int)g_poll_cnt,
               (unsigned int)g_read_cnt,
               (unsigned int)g_alloc_gate_cnt);

        osDelay(1000);
        //osDelay(10);
    }
#endif
    #if 1
    /* 3. 调用 C++ 接口，创建 TCP 服务端 */
    if (TcpServer_Open(TCP_SERVER_PORT) != 0)
    {
        printf("TCP listen :%u failed\r\n", (unsigned int)TCP_SERVER_PORT);
        for (;;)
        {
            osDelay(1000);
        }
    }
    printf("TCP server listening on :%u\r\n", (unsigned int)TCP_SERVER_PORT);

    /* 4. 服务端主循环：接入 → 收帧 → 处理 → 断开 */
    for (;;)
    {
        if (TcpServer_Accept() != 0)
        {
            osDelay(10);
            continue;
        }
        printf("-- client connected\r\n");

        for (;;)
        {
            int n = TcpServer_Receive(s_rx_frame, (uint32_t)sizeof(s_rx_frame));
            if (n <= 0)
            {
                break;                 /* 对端关闭或出错 → 结束本连接 */
            }

            /* 打印收到的原始数据 */
            //tcp_dump_rx(s_rx_frame, n);

            /* TODO：接真正的帧解析（0x55AA | ver | chan | cmd | seq | len | payload | CRC16-Modbus）；
             * 当前先原样回显，用于确认 PC 与板端双向通路已通。 */
            if (TcpServer_Send(s_rx_frame, (uint32_t)n) != 0)
            {
                break;
            }
        }

        printf("-- client disconnected\r\n");
        TcpServer_CloseClient();
    }

    #endif
}