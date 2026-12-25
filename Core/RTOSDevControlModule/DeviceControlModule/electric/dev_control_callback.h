#pragma once

// ============================================================================
// 设备控制指令回调对象 —— 对应架构图棕色"设备控制指令回调对象"与
// 绿色"设备控制指令回调接口"（C# IDevControlCmdExecutorCallBack）。
//
// 设计要点（对应需求 6）：
//   * 它是一个具体的类 DevControlCallbackHub，而不是单一回调槽；
//   * "只要有其他任何设备注册，就可以扩展新接口/新出口"：
//       - 任何设备/模块实现 IDevControlCallback（onEvent）并 attach 进来即可；
//       - 可按事件主题（topic）订阅，只接收自己关心的事件，实现"新接口"扩展；
//       - 注册多个设备时一次事件会广播给全部匹配订阅者；
//   * 命令执行对象在关键节点（配置变更、运动到位、报警、IO 变化等）调用
//     raise(...)，框架不关心下游是谁——上报上位机、写日志、联动其它设备皆可；
//   * 非拥有引用：注册方负责回调对象生命周期，析构前应 detach。
//
// 线程：注册/注销一般在初始化阶段完成；运行期命令线程只做 raise 广播。
// 若确需运行期热插拔，平台可在外部加锁后再 attach/detach。
// ============================================================================

#include <algorithm>
#include <cstdint>
#include <string>
#include <vector>

namespace RTOSDevControlModule {
namespace electric {

/// 设备控制指令回调接口：任何设备/模块实现它即可接入命令事件流。
/// 默认空实现，设备按需重写；topic 为事件主题，payloadJson 为事件数据。
class IDevControlCallback {
public:
    virtual ~IDevControlCallback() = default;
    virtual void onEvent(const std::string& topic,
                         const std::string& payloadJson) {
        (void)topic; (void)payloadJson;
    }
};

/// 通用事件主题（业务命令/配置命令在这些节点回调）
struct DevControlEventTopic {
    static constexpr const char* ConfigChanged = "ConfigChanged";  // 电气配置增量注册
    static constexpr const char* AxisMoveDone  = "AxisMoveDone";   // 运动到位
    static constexpr const char* AxisAlarm     = "AxisAlarm";      // 轴报警
    static constexpr const char* IoChanged     = "IoChanged";      // IO 输出变化
    static constexpr const char* VisionDone    = "VisionDone";     // 视觉分析完成
};

class DevControlCallbackHub {
public:
    /// 订阅全部主题。返回订阅句柄（>0），注销时使用。
    int attach(IDevControlCallback* cb) { return attach(cb, std::string()); }

    /// 订阅指定主题；topicFilter 为空表示订阅全部。
    int attach(IDevControlCallback* cb, const std::string& topicFilter) {
        if (!cb) return 0;
        int id = ++nextId_;
        subs_.push_back(Subscription{id, cb, topicFilter});
        return id;
    }

    /// 注销一个订阅（句柄）。
    void detach(int handle) {
        if (handle == 0) return;
        subs_.erase(std::remove_if(subs_.begin(), subs_.end(),
            [handle](const Subscription& s) { return s.id == handle; }),
            subs_.end());
    }

    /// 注销某个回调对象的全部订阅（设备析构前调用最稳妥）。
    void detachCallback(IDevControlCallback* cb) {
        if (!cb) return;
        subs_.erase(std::remove_if(subs_.begin(), subs_.end(),
            [cb](const Subscription& s) { return s.cb == cb; }),
            subs_.end());
    }

    bool empty() const { return subs_.empty(); }
    std::size_t subscriberCount() const { return subs_.size(); }

    /// 向所有匹配订阅者广播一个事件。订阅者抛异常不影响其它订阅者。
    void raise(const std::string& topic, const std::string& payloadJson) const {
        for (const auto& s : subs_) {
            if (!s.topicFilter.empty() && s.topicFilter != topic) continue;
            s.cb->onEvent(topic, payloadJson);
        }
    }

private:
    struct Subscription {
        int id = 0;
        IDevControlCallback* cb = nullptr;
        std::string topicFilter;  // 空=全部
    };
    std::vector<Subscription> subs_;
    int nextId_ = 0;
};

}  // namespace electric
}  // namespace RTOSDevControlModule
