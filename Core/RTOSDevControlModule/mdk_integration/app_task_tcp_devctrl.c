/*
 * app_task_tcp_devctrl.c —— 设备控制模块「TCP 接收 + 命令执行」任务接线参考
 * ============================================================================
 * 这不是可直接覆盖你工程的文件，而是对照写法：在现有
 * Core/App/app_task_tcp.c 的 StartTcpCommandTask 中，把 RTOSDevControlModule
 * 命令子系统的初始化、监听启动与命令任务启动加进去。
 *
 * 与运控卡通信的任务优先级最高（见 CommonModule/os/os_priority.h）：
 *   EcatServiceTask  osPriorityRealtime (48)  —— 运控卡 EtherCAT 通信，最高
 *   PressureControl  osPriorityHigh     (40)
 *   本任务 TcpCommandTask osPriorityAboveNormal (32) —— 只做初始化 + 维护
 *   LwIP tcpip 线程  TCPIP_THREAD_PRIO  (32)  —— 收包/回包、快命令就地执行
 *   命令任务 CmdExecuteTask RTOSDEV_PRIO_CMD_EXECUTE (24) —— 阻塞型运动命令
 * 命令任务优先级严格低于运控卡通信任务，等待型运动命令不会抢占总线周期。
 *
 * 线程归属：
 *   本任务            —— 初始化 + 建立监听 + 启动命令任务 + 系统侧维护。
 *   LwIP tcpip 线程   —— accept / recv / err / sent 回调；对每帧做"分帧 + 分级"：
 *                        快命令（IO、状态查询、停轴/急停）就地执行并回包；
 *                        阻塞型运动命令只投命令通道，立即返回，不独占协议栈线程。
 *   CmdExecuteTask    —— 阻塞式从命令通道取件（osMessageQueueGet），执行阻塞型
 *                        运动命令，回包经发送队列交回 tcpip 线程写出。
 *
 * 前提：main.c 中 MX_LWIP_Init() 已调用，tcpip 线程已在跑。
 * ============================================================================
 */
#include "main.h"
#include "myiic.h"
#include "pcf8574.h"
#include "lwip.h"
#include "cmsis_os.h"
#include "NetworkModule/transport/lwip/rtosdev_lwip_bridge.h"

/* 以太网诊断计数如仍需要可保留；
 * 建议把 printf 移出本任务与回调线程的高频路径，避免拖慢网络任务。 */
extern volatile uint32_t g_poll_cnt;
extern volatile uint32_t g_read_cnt;
extern volatile uint32_t g_alloc_gate_cnt;

void StartTcpCommandTask(void *argument)
{
    (void)argument;

    /* ---- 步骤 1：初始化命令子系统（仅一次）-----------------------------
     * 内部完成：建硬件平台 -> 三个驱动工厂（内建接口注册表）->
     * 模块电气管理（按电气配置建运控卡/设备/视觉驱动对象）->
     * 业务指令执行对象（显式注册 33 条指令：G5 业务 29 条
     * [Basic 25 + CategoryA 4] + 系统配置 4 条）->
     * 命令通道（阻塞取件）。
     * 返回 0 成功，-1 失败（失败时停在此处，便于串口定位）。 */
    if (RTOSDEV_Init() != 0) {
        for (;;) {
            osDelay(1000);
        }
    }

    /* ---- 步骤 2：建立 TCP 监听（9000 端口）-----------------------------
     * 内部经 tcpip_callback() 把建 pcb 的动作丢给 tcpip 线程执行，
     * 因此本任务上下文直接调用是线程安全的，且调用即返回（不等 accept）。 */
    if (RTOSDEV_TcpStart(9000) != 0) {
        for (;;) {
            osDelay(1000);
        }
    }

    /* ---- 步骤 3：启动命令任务（阻塞取件执行阻塞型运动命令）--------------
     * 优先级 RTOSDEV_PRIO_CMD_EXECUTE(24) 严格低于运控卡通信任务(48)；
     * 命令任务平时阻塞在 osMessageQueueGet 上、不占 CPU，取件时延为任务切换级。 */
    if (RTOSDEV_CommandTaskStart(RTOSDEV_PRIO_CMD_EXECUTE) != 0) {
        for (;;) {
            osDelay(1000);
        }
    }

    /* ---- 步骤 4：系统侧维护循环 ----------------------------------------
     * 收发与命令执行都不在本任务：本循环只做系统侧维护（可放健康检查/日志节流）。 */
    for (;;) {
        RTOSDEV_TcpPoll();
        osDelay(100);
    }
}
