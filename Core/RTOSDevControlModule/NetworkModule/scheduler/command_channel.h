#pragma once

// ============================================================================
// 命令通道 —— 执行分级 + 阻塞式取件（真机命令任务 / 主机命令线程共用）
//
// 取件方式：命令任务阻塞等待队列消息（os::MessageQueue::get，永久等待），
// 取件时延降到任务切换级，不再"定时轮询 + 延时"。
//
// 分级：把某条连接的通讯对象接入通道后，它的阻塞型运动命令（等待到位）不再
// 在协议栈回调线程里跑，而是入队由命令任务取出执行；快命令（IO 读写、状态
// 查询、停轴/急停）不经过本通道，仍在回调线程就地执行，保住急停到达性。
//
// 平台无关：真机命令任务循环跑 runOnce(os::kWaitForever)（osMessageQueueGet），
// 主机命令线程同样跑 runOnce，语义一致，便于 PC 侧验证。
// ============================================================================

#include <atomic>
#include <cstddef>
#include <string>

#include "CommonModule/os/os_message_queue.h"
#include "DeviceControlModule/app/dev_control_module_mng.h"
#include "NetworkModule/object/comm_object.h"

namespace RTOSDevControlModule {
namespace sch {

class CommandChannel {
public:
    explicit CommandChannel(std::size_t capacity) : q_(capacity) {}

    ~CommandChannel() {
        void* m = nullptr;
        while (q_.get(m, os::kNoWait)) delete static_cast<Item*>(m);
    }

    CommandChannel(const CommandChannel&) = delete;
    CommandChannel& operator=(const CommandChannel&) = delete;

    /// 把某条连接的通讯对象接入本通道：其阻塞型命令改为入队执行。
    /// module 用于查询命令是否阻塞（isBlockingCmd）。
    void attach(app::DevControlModuleMng* module, comm::CommObject* link) {
        link->setDeferHook([this, module, link](const std::string& cmdId,
                                                const std::string& payload) -> bool {
            if (!module || !module->isBlockingCmd(cmdId)) return false;  // 快命令就地执行
            return submit(link, payload);
        });
    }

    /// 入队一条阻塞命令；队列满则返回 false（调用方退回就地执行，保证不丢命令）。
    bool submit(comm::CommObject* link, const std::string& payload) {
        auto* it = new Item{link, payload};
        if (!q_.put(it, os::kNoWait)) {
            delete it;
            return false;
        }
        pending_.fetch_add(1, std::memory_order_relaxed);
        return true;
    }

    /// 命令任务循环体：阻塞取一件并执行、回包。
    /// 返回 false 表示在 timeoutMs 内没有取到（kWaitForever 时不会返回 false）。
    bool runOnce(uint32_t timeoutMs = os::kWaitForever) {
        void* m = nullptr;
        if (!q_.get(m, timeoutMs)) return false;
        Item* it = static_cast<Item*>(m);
        pending_.fetch_sub(1, std::memory_order_relaxed);
        if (it->link) it->link->respondAsync(it->payload);  // sink 线程安全由传输层保证
        delete it;
        return true;
    }

    int pending() const { return pending_.load(std::memory_order_relaxed); }

private:
    struct Item {
        comm::CommObject* link;
        std::string payload;
    };

    os::MessageQueue q_;
    std::atomic<int> pending_{0};
};

}  // namespace sch
}  // namespace RTOSDevControlModule
