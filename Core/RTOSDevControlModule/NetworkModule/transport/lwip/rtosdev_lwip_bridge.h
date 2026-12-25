#ifndef RTOSDEV_LWIP_TCP_BRIDGE_H
#define RTOSDEV_LWIP_TCP_BRIDGE_H

// ============================================================================
// STM32 / LwIP raw/callback TCP 接入 —— 通讯对象的真机传输实现。
//
// 线程模型（避让运控卡通信任务，运控卡通信优先级最高）：
//   * LwIP tcpip 线程（TCPIP_THREAD_PRIO）
//       —— accept / recv / err / sent 回调。收到字节做"分帧 + 分级"：
//          快命令（IO 读写、状态查询、停轴/急停）在此就地执行并回包，保住急停的到达性；
//          阻塞型运动命令（等待到位）只把负载投进命令通道，立即返回，不独占协议栈线程。
//   * 命令任务（CmdExecuteTask，RTOSDEV_CommandTaskStart 创建）
//       —— 阻塞式从命令通道取件（osMessageQueueGet，永久等待），执行阻塞型运动命令，
//          回包经发送队列 + tcpip_callback 交回 tcpip 线程写出。
//
// 优先级（见 CommonModule/os/os_priority.h）：
//   BusEthercat(48) > TcpipStack(32) >= CmdExecute(24)。
//   命令任务优先级必须低于运控卡通信任务，避免等待型运动命令抢占总线周期。
//
// 为什么用 raw/callback API 而不是 socket：现有工程 lwipopts 未开启
// LWIP_SOCKET/LWIP_NETCONN，raw API 在 NO_SYS=0 下同样可用，且无需改动已验证
// 跑通的网络栈配置。tcpip_init 已由 MX_LWIP_Init 完成。
// ============================================================================

#include <stdint.h>

#ifdef __cplusplus
extern "C" {
#endif

// 初始化命令子系统（构建硬件平台、电气配置、模块、命令通道）。任务开头调用一次，返回 0。
int RTOSDEV_Init(void);

// 启动 TCP 监听（内部经 tcpip_callback 创建 pcb，可在任意任务调用）。返回 0 成功。
int RTOSDEV_TcpStart(uint16_t port);

// 启动命令任务：阻塞取件执行阻塞型运动命令并回包。
// prio 取 os::TaskPrio::CmdExecute（必须低于运控卡通信任务优先级）。返回 0 成功。
int RTOSDEV_CommandTaskStart(uint32_t prio);

// 命令任务优先级（数值等于 CommonModule/os/os_priority.h 的 os::TaskPrio::CmdExecute）。
// 约束：必须低于运控卡 EtherCAT 通信任务(BusEthercat=48)，见该头文件。
#define RTOSDEV_PRIO_CMD_EXECUTE  24u

// 维护钩子：命令执行已由独立命令任务承担，本函数保留供维护任务做其它轮询。
void RTOSDEV_TcpPoll(void);

#ifdef __cplusplus
}
#endif

#endif  // RTOSDEV_LWIP_TCP_BRIDGE_H
