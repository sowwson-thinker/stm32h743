#pragma once

// ============================================================================
// 设备控制指令插件管理对象 —— 对应架构图绿色立方体
//   "设备控制指令插件管理对象"（G5 BasicRobot._CreateDevControlCmdFactory 的路由表）
//
// 设计：
//   * 每条指令 ID 对应一个"命令工厂函数"，运行期显式注册（不使用静态对象自注册，
//     以兼容 armclang -fno-threadsafe-statics）；
//   * 工厂在派发时 new 出指令对象，执行完即销毁，避免命令对象长期持有状态；
//   * CategoryBasic 与 CategoryA 命令注册进同一张表。
// ============================================================================

#include <functional>
#include <map>
#include <memory>
#include <string>

#include "DeviceControlModule/core/idev_control_cmd.h"

namespace RTOSDevControlModule {
namespace core {

class DevControlContext;

using DevControlCmdFactory = std::function<std::unique_ptr<IDevControlCmd>()>;

class DevControlCmdPluginManager {
public:
    void registerCmd(const std::string& cmdId, DevControlCmdFactory factory) {
        factories_[cmdId] = std::move(factory);
    }

    bool contains(const std::string& cmdId) const {
        return factories_.find(cmdId) != factories_.end();
    }

    std::size_t count() const { return factories_.size(); }

    /// 按命令 ID 创建指令对象；未注册返回 nullptr（对应 C# 抛 NotImplementedException）
    std::unique_ptr<IDevControlCmd> create(const std::string& cmdId) const {
        auto it = factories_.find(cmdId);
        if (it == factories_.end()) return nullptr;
        return it->second();
    }

    /// 该命令是否为阻塞型（会等待硬件到位）。首次查询时创建一次命令对象读取其
    /// blocking() 标记并缓存，之后零开销；命令派发层据此做执行分级。
    bool isBlocking(const std::string& cmdId) const {
        auto cached = blockingCache_.find(cmdId);
        if (cached != blockingCache_.end()) return cached->second;
        bool blocking = false;
        auto it = factories_.find(cmdId);
        if (it != factories_.end()) {
            std::unique_ptr<IDevControlCmd> cmd = it->second();
            blocking = cmd && cmd->blocking();
        }
        blockingCache_[cmdId] = blocking;
        return blocking;
    }

private:
    std::map<std::string, DevControlCmdFactory> factories_;
    mutable std::map<std::string, bool> blockingCache_;  // isBlocking 惰性缓存
};

}  // namespace core
}  // namespace RTOSDevControlModule
