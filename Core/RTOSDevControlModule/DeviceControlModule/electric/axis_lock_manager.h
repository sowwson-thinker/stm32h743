#pragma once

// 轴锁定管理 —— 对应 C# ExecuteWithAxisLock / GetAxisLockState 的"轴占用"语义。
// 调试运动命令执行期间占用目标轴，避免并发调试命令同时驱动同一物理轴。
// 真机上命令在单一 TcpCommandTask 内串行执行，这里仍保留锁语义以：
//   1) 与原框架行为一致（RtCmdGetAxisLockState 可查询）；
//   2) 将来多连接/多任务并发时直接生效。

#include <map>
#include <mutex>
#include <string>

namespace RTOSDevControlModule {
namespace electric {

class AxisLockManager {
public:
    // 尝试对 "cardGuid:axisIndex" 加锁。返回 true 表示拿到锁。
    bool lock(const std::string& cardGuid, int axisIndex) {
        std::lock_guard<std::mutex> g(mtx_);
        const std::string key = makeKey(cardGuid, axisIndex);
        if (locked_.count(key)) return false;
        locked_[key] = true;
        return true;
    }

    void unlock(const std::string& cardGuid, int axisIndex) {
        std::lock_guard<std::mutex> g(mtx_);
        locked_.erase(makeKey(cardGuid, axisIndex));
    }

    bool isLocked(const std::string& cardGuid, int axisIndex) const {
        std::lock_guard<std::mutex> g(mtx_);
        return locked_.find(makeKey(cardGuid, axisIndex)) != locked_.end();
    }

    // RAII 守卫，保证异常/提前 return 也能释放锁
    class Guard {
    public:
        Guard(AxisLockManager& mgr, std::string card, int axis)
            : mgr_(mgr), card_(std::move(card)), axis_(axis), held_(false) {}
        ~Guard() { if (held_) mgr_.unlock(card_, axis_); }

        bool tryLock() {
            held_ = mgr_.lock(card_, axis_);
            return held_;
        }
        bool held() const { return held_; }

    private:
        AxisLockManager& mgr_;
        std::string card_;
        int axis_;
        bool held_;
    };

private:
    static std::string makeKey(const std::string& cardGuid, int axisIndex);
    mutable std::mutex mtx_;
    std::map<std::string, bool> locked_;
};

}  // namespace electric
}  // namespace RTOSDevControlModule
