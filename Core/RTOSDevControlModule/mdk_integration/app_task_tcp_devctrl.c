/*
 * app_task_tcp_devctrl.c —— 设备控制模块「TCP 接收 + 命令执行」任务接线（当前工程实际写法）
 * ============================================================================
 * 本文件内容已与 Core/App/app_task_tcp.c 的 StartTcpCommandTask 保持同步，
 * 可直接对照或整段搬运到 MDK 工程；下方代码块即该文件的完整内容。
 *
 * 线程归属：
 *   本任务 TcpCommandTask osPriorityAboveNormal (32) —— 初始化 + 建监听 + 启动命令任务 + 维护
 *   LwIP tcpip 线程  TCPIP_THREAD_PRIO (32) —— accept / recv / err / sent 回调；对每帧
 *                       做"分帧 + 分级"：快命令（IO、状态查询、停轴/急停）就地执行并回包；
 *                       阻塞型运动命令只投命令通道，立即返回，不独占协议栈线程。
 *   CmdExecuteTask   RTOSDEV_PRIO_CMD_EXECUTE (24) —— 阻塞式取件（osMessageQueueGet），
 *                       执行阻塞型运动命令，回包经发送队列交回 tcpip 线程写出。
 * 优先级：BusEthercat(48) > TcpipStack(32) >= CmdExecute(24)，命令任务不得抢占总线周期。
 *
 * 初始化打印：由链路内部 RTOSDEV_DIAG 产出（编译期开关 RTOSDEV_DIAG_INIT_LOG，默认 1），
 *   真机字符经 fputc 重定向到 USART1；顺序与装配顺序一致，逐条核对即可判定初始化结果。
 *   完整预期日志见 docs/初始化自检日志对照.md。
 *
 * 前提：main.c 中 MX_LWIP_Init() 已调用，tcpip 线程已在跑。
 * ============================================================================
 */
#include "main.h"
#include "myiic.h"
#include "pcf8574.h"
#include "lwip.h"
#include "cmsis_os.h"
#include "tcp_server_c.h"
#include "NetworkModule/transport/lwip/rtosdev_lwip_bridge.h"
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

/* 设备控制模块 TCP 服务端口：与 PC 侧既有对接端口保持一致（见 tcp_server_c.h） */
#define RTOSDEV_TCP_PORT      TCP_SERVER_PORT

/* 单帧最多打印的字节数：0 = 不限制。
 * printf 每个字符都走 fputc 轮询 USART1，115200 下约 87us/字符，
 * 长帧打印会成为主要耗时，用上限截断更稳。 */
#define TCP_RX_DUMP_MAX       128

/* 单帧接收缓冲：放静态区，避免 512 字节挤占任务栈 */
#if 0  /* ---- 旧「TcpServer 回显」验证路径，已由 RTOSDevControlModule 命令链路替代 ---- */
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
#endif

/* ---- 初始化 + 监听 + 命令任务 + 维护 ---- */
void StartTcpCommandTask(void *argument)
{
    (void)argument;

    /* ==================================================================
     * 设备控制模块（RTOSDevControlModule）初始化 —— 上电自检链路
     *
     * 打印由链路内部产出，编译期开关 RTOSDEV_DIAG_INIT_LOG（默认 1），
     * 真机字符经 fputc 重定向到 USART1，顺序与装配顺序严格一致：
     *   [INIT] 平台类型注册 -> 接线表解析 -> 工厂接口解析 -> 电气装配
     *          -> 驱动对象生成 -> 逻辑轴绑定 -> 指令/绑定器注册 -> 传输层启动
     * 逐条对照即可判定初始化是否成功，哪一步失败可直接定位到环节。
     * ================================================================== */

    /* ---- 步骤 1：初始化命令子系统（仅一次）------------------------
     * 内部完成：建硬件平台 -> 三个驱动工厂（内建接口注册表）->
     * 模块电气管理（按电气配置建运控卡/设备/视觉驱动对象）->
     * 业务指令执行对象（显式注册 G5 业务指令 + 系统配置指令）->
     * 命令通道（阻塞取件）。返回 0 成功，-1 失败（失败停在打印之后）。 */
    if (RTOSDEV_Init() != 0)
    {
        printf("[INIT] rtosdev init FAILED, halted\r\n");
        for (;;)
        {
            osDelay(1000);
        }
    }

    /* ---- 步骤 2：建立 TCP 监听 --------------------------------------
     * 内部经 tcpip_callback() 把建 pcb 的动作丢给 tcpip 线程执行，
     * 本任务上下文直接调用即线程安全，且调用即返回（不等 accept）。 */
    if (RTOSDEV_TcpStart(RTOSDEV_TCP_PORT) != 0)
    {
        printf("[INIT] tcp start FAILED port=%u, halted\r\n",
               (unsigned int)RTOSDEV_TCP_PORT);
        for (;;)
        {
            osDelay(1000);
        }
    }

    /* ---- 步骤 3：启动命令任务（阻塞取件执行阻塞型运动命令）----------
     * 优先级 RTOSDEV_PRIO_CMD_EXECUTE(24) 严格低于运控卡通信任务(48)，
     * 平时阻塞在 osMessageQueueGet 上、不占 CPU，取件时延为任务切换级。 */
    if (RTOSDEV_CommandTaskStart(RTOSDEV_PRIO_CMD_EXECUTE) != 0)
    {
        printf("[INIT] cmd task start FAILED, halted\r\n");
        for (;;)
        {
            osDelay(1000);
        }
    }

    printf("[INIT] rtosdev ready: listen :%u, cmd task prio=%u\r\n",
           (unsigned int)RTOSDEV_TCP_PORT,
           (unsigned int)RTOSDEV_PRIO_CMD_EXECUTE);

    /* ---- 步骤 4：系统侧维护循环 ------------------------------------
     * 收包与命令执行都不在本任务：本循环只做系统侧维护（健康检查等）。 */
    for (;;)
    {
        RTOSDEV_TcpPoll();
        osDelay(100);
    }
}
