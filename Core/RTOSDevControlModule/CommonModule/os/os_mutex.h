#pragma once

// ============================================================================
// OS 互斥量抽象 —— 主机(POSIX)与真机(FreeRTOS/CMSIS-RTOS2)共用
//
// 为什么不用 std::mutex：Arm Compiler 6 的 libcxx 里 <mutex> 会经
//   <__mutex_base> -> <system_error> -> <__errc> 引用 ENOTSUP / ECANCELED /
//   EOWNERDEAD / ENOTRECOVERABLE 这几个 POSIX 扩展错误码，而 MDK 的
//   <errno.h>（armlib）只含 C 标准的 EDOM / EILSEQ / ERANGE，于是报
//   "use of undeclared identifier 'ENOTSUP'" 并连锁导致
//   "no type named 'mutex' in namespace 'std'"。
//   且即便补齐错误码，bare-metal 下 std::mutex 也缺少底层线程实现。
//
// 因此真机侧统一走 CMSIS-RTOS2 的 osMutexNew / osMutexAcquire / osMutexRelease，
// 主机侧仍用 std::mutex，语义一致，供 PC 侧验证。
//
// 用法与 std::lock_guard 相同：
//   mutable os::Mutex mtx_;
//   os::LockGuard g(mtx_);   // 出作用域自动释放，提前 return 也安全
// ============================================================================

#include <cstdint>

#if defined(RTOSDEV_TARGET_FREERTOS)
#include "cmsis_os2.h"
#elif defined(RTOSDEV_TARGET_POSIX)
#include <mutex>
#else
#error "必须定义 RTOSDEV_TARGET_FREERTOS 或 RTOSDEV_TARGET_POSIX 之一"
#endif

namespace RTOSDevControlModule {
namespace os {

class Mutex {
public:
    Mutex() {
#if defined(RTOSDEV_TARGET_FREERTOS)
        id_ = osMutexNew(nullptr);
#endif
    }

    ~Mutex() {
#if defined(RTOSDEV_TARGET_FREERTOS)
        if (id_) osMutexDelete(id_);
#endif
    }

    Mutex(const Mutex&) = delete;
    Mutex& operator=(const Mutex&) = delete;

    void lock() {
#if defined(RTOSDEV_TARGET_FREERTOS)
        if (id_) (void)osMutexAcquire(id_, osWaitForever);
#elif defined(RTOSDEV_TARGET_POSIX)
        mtx_.lock();
#endif
    }

    void unlock() {
#if defined(RTOSDEV_TARGET_FREERTOS)
        if (id_) (void)osMutexRelease(id_);
#elif defined(RTOSDEV_TARGET_POSIX)
        mtx_.unlock();
#endif
    }

private:
#if defined(RTOSDEV_TARGET_FREERTOS)
    osMutexId_t id_ = nullptr;
#elif defined(RTOSDEV_TARGET_POSIX)
    std::mutex mtx_;
#endif
};

// RAII 守卫，语义等价 std::lock_guard。
class LockGuard {
public:
    explicit LockGuard(Mutex& m) : m_(&m) { m_->lock(); }
    ~LockGuard() {
        if (m_) m_->unlock();
    }

    LockGuard(const LockGuard&) = delete;
    LockGuard& operator=(const LockGuard&) = delete;

private:
    Mutex* m_;
};

}  // namespace os
}  // namespace RTOSDevControlModule
