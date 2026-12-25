#pragma once

// ============================================================================
// OS 消息队列抽象 —— 主机(POSIX)与真机(FreeRTOS/CMSIS-RTOS2)共用
//
// 用于「取件方式」改造：命令任务不再"定时轮询 + 延时"取件，而是阻塞式等待
// 队列消息，取件时延降到任务切换级：
//   * 真机：CMSIS-RTOS2 osMessageQueue，Get 永久等待时任务挂起、让出 CPU；
//   * 主机：std::mutex + condition_variable，语义一致，供 PC 侧验证分级调度。
//
// 元素为 void*（通常指向堆上消息对象，由取件方负责释放）。
// ============================================================================

#include <cstddef>
#include <cstdint>

#if defined(RTOSDEV_TARGET_FREERTOS)
#include "cmsis_os2.h"
#elif defined(RTOSDEV_TARGET_POSIX)
#include <chrono>
#include <condition_variable>
#include <deque>
#include <mutex>
#else
#error "必须定义 RTOSDEV_TARGET_FREERTOS 或 RTOSDEV_TARGET_POSIX 之一"
#endif

namespace RTOSDevControlModule {
namespace os {

constexpr uint32_t kNoWait = 0;              // 不等待，满/空立即返回
constexpr uint32_t kWaitForever = 0xFFFFFFFFu;  // 永久等待

class MessageQueue {
public:
    explicit MessageQueue(std::size_t capacity) {
#if defined(RTOSDEV_TARGET_FREERTOS)
        q_ = osMessageQueueNew(static_cast<uint32_t>(capacity), sizeof(void*), nullptr);
        (void)q_;
#elif defined(RTOSDEV_TARGET_POSIX)
        cap_ = capacity ? capacity : 1;
#else
        (void)capacity;
#endif
    }

    ~MessageQueue() {
#if defined(RTOSDEV_TARGET_FREERTOS)
        if (q_) osMessageQueueDelete(q_);
#endif
    }

    MessageQueue(const MessageQueue&) = delete;
    MessageQueue& operator=(const MessageQueue&) = delete;

    // 放入一条消息。timeoutMs 取 kNoWait / kWaitForever 或具体毫秒。
    bool put(void* msg, uint32_t timeoutMs = kNoWait) {
#if defined(RTOSDEV_TARGET_FREERTOS)
        if (!q_) return false;
        return osMessageQueuePut(q_, &msg, 0, toTicks(timeoutMs)) == osOK;
#elif defined(RTOSDEV_TARGET_POSIX)
        std::unique_lock<std::mutex> lk(mtx_);
        if (q_.size() >= cap_) {
            if (timeoutMs == kNoWait) return false;
            if (timeoutMs == kWaitForever) {
                cv_.wait(lk, [this] { return q_.size() < cap_; });
            } else if (!cv_.wait_for(lk, std::chrono::milliseconds(timeoutMs),
                                     [this] { return q_.size() < cap_; })) {
                return false;
            }
        }
        q_.push_back(msg);
        cv_.notify_all();
        return true;
#else
        (void)msg; (void)timeoutMs; return false;
#endif
    }

    // 阻塞式取出一条消息。成功时 msg 指向消息对象。
    bool get(void*& msg, uint32_t timeoutMs = kWaitForever) {
#if defined(RTOSDEV_TARGET_FREERTOS)
        if (!q_) return false;
        return osMessageQueueGet(q_, &msg, nullptr, toTicks(timeoutMs)) == osOK;
#elif defined(RTOSDEV_TARGET_POSIX)
        std::unique_lock<std::mutex> lk(mtx_);
        if (q_.empty()) {
            if (timeoutMs == kNoWait) return false;
            if (timeoutMs == kWaitForever) {
                cv_.wait(lk, [this] { return !q_.empty(); });
            } else if (!cv_.wait_for(lk, std::chrono::milliseconds(timeoutMs),
                                     [this] { return !q_.empty(); })) {
                return false;
            }
        }
        msg = q_.front();
        q_.pop_front();
        cv_.notify_all();
        return true;
#else
        (void)msg; (void)timeoutMs; return false;
#endif
    }

private:
#if defined(RTOSDEV_TARGET_FREERTOS)
    static uint32_t toTicks(uint32_t ms) {
        if (ms == kWaitForever) return osWaitForever;
        if (ms == kNoWait) return 0;
        uint32_t freq = osKernelGetTickFreq();
        if (freq == 0) freq = 1000;
        return static_cast<uint32_t>((static_cast<uint64_t>(ms) * freq) / 1000u);
    }
    osMessageQueueId_t q_ = nullptr;
#elif defined(RTOSDEV_TARGET_POSIX)
    std::mutex mtx_;
    std::condition_variable cv_;
    std::deque<void*> q_;
    std::size_t cap_ = 1;
#endif
};

}  // namespace os
}  // namespace RTOSDevControlModule
