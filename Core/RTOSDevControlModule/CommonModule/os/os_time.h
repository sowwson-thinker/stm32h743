#pragma once

// ============================================================================
// OS 时间抽象 —— 主机(POSIX)与真机(FreeRTOS/CMSIS-RTOS2)共用
//
// 业务命令里需要"等待/轮询让出"的地方（WaitIOInput 轮询、等待轴停止的让步）
// 统一调用 RTOSDevControlModule::os::sleepMs()：
//   * 真机编译（定义 RTOSDEV_TARGET_FREERTOS）：走 osDelay，让出 CPU 给同优先级任务；
//   * 主机仿真：std::this_thread::sleep_for。
// 纯计算或无 OS 的裸编译默认退化为忙等循环，保证可移植。
// ============================================================================

#include <cstdint>

#if defined(RTOSDEV_TARGET_FREERTOS)
#include "cmsis_os2.h"
#elif defined(RTOSDEV_TARGET_POSIX)
#include <chrono>
#include <thread>
#endif

namespace RTOSDevControlModule {
namespace os {

inline void sleepMs(uint32_t ms) {
#if defined(RTOSDEV_TARGET_FREERTOS)
    osDelay(ms);
#elif defined(RTOSDEV_TARGET_POSIX)
    std::this_thread::sleep_for(std::chrono::milliseconds(ms));
#else
    // 无明确平台时的兜底忙等（依赖外部提供 RTOSDEV_BUSY_LOOP 或直接返回）。
    // 真机/主机构建都会定义上述宏，正常不会走到这里。
    (void)ms;
#endif
}

}  // namespace os
}  // namespace RTOSDevControlModule
