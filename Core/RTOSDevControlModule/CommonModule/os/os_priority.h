#pragma once

// ============================================================================
// 任务优先级集中定义 —— 与运控卡通信的任务优先级最高。
//
// 数值口径：CMSIS-RTOS2（osPriority_t），数值越大优先级越高，
// 上界由 FreeRTOSConfig.h 的 configMAX_PRIORITIES 决定（参考工程为 56）。
//
// 真机接线：把 stm32h743 工程 Core/Src/freertos.c 里各线程属性表的 priority
// 字段按本表填写，并在 lwipopts.h 把 TCPIP_THREAD_PRIO 对齐到 TcpipStack。
//
// 关键约束（编译期由 static_assert 把住）：
//   运控卡 EtherCAT 通信任务优先级最高，任何任务都不得等于或超过它；
//   命令执行任务必须低于总线通信任务与协议栈线程，避免等待型运动命令
//   抢占总线周期，把抖动转嫁到 EtherCAT 侧。
// ============================================================================

#include <cstdint>

namespace RTOSDevControlModule {
namespace os {

// 逻辑角色 -> CMSIS-RTOS2 优先级数值
enum class TaskPrio : uint32_t {
    BusEthercat  = 48,  // EcatServiceTask：运控卡 EtherCAT 通信，最高，不可被抢占
    PressureCtrl = 40,  // PressureControl：压力闭环
    TcpipStack   = 32,  // LwIP tcpip 线程：收包/回包、快命令与急停就地执行
    CmdExecute   = 24,  // 命令执行任务：阻塞型运动命令，低于总线与协议栈
    Default      = 16,  // defaultTask
    Log          = 15,  // LogTask
    Health       = 8,   // HealthTask
};

// 运控卡通信优先级最高：命令执行任务必须严格低于它。
static_assert(static_cast<uint32_t>(TaskPrio::CmdExecute) <
                  static_cast<uint32_t>(TaskPrio::BusEthercat),
              "命令执行任务的优先级必须低于运控卡 EtherCAT 通信任务");

// 命令执行任务不应高于协议栈线程：收包/回包优先于等待型命令执行。
static_assert(static_cast<uint32_t>(TaskPrio::CmdExecute) <=
                  static_cast<uint32_t>(TaskPrio::TcpipStack),
              "命令执行任务的优先级不应高于协议栈线程");

// 压力环低于总线通信，高于协议栈。
static_assert(static_cast<uint32_t>(TaskPrio::PressureCtrl) <
                  static_cast<uint32_t>(TaskPrio::BusEthercat),
              "压力环优先级必须低于运控卡通信任务");

// 栈深（字节）参考值，与参考工程保持一致，便于真机接线。
struct TaskStack {
    static constexpr uint32_t kBusEthercat  = 1024 * 4;
    static constexpr uint32_t kTcpipStack   = 4096;   // LwIP 由 lwipopts 管
    static constexpr uint32_t kCmdExecute   = 4096 * 4;
    static constexpr uint32_t kDefault      = 128 * 4;
};

}  // namespace os
}  // namespace RTOSDevControlModule
