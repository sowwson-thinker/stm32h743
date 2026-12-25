#pragma once

// ============================================================================
// 设备控制业务指令执行上下文 —— 对应 G5 BasicRobot 给每条命令注入的两类依赖：
//   IAxisControl                                  -> 运控卡驱动（共同落点）
//   Dictionary<Guid,int> logicAxisesPhysicalAxisBindInfo -> 逻辑轴 -> 物理轴绑定
//   Dictionary<Guid,IStateReadWrite> stateIOInstances     -> 平台 IO 点位实例
//
// 业务指令以"逻辑轴 GUID / IO 点位 GUID"寻址；本上下文负责把它们解析到
// 模块电气管理对象里的具体驱动对象与物理通道，并提供轴锁定（RAII）。
// ============================================================================

#include <functional>
#include <map>
#include <memory>
#include <string>

#include "DeviceControlModule/electric/axis_lock_manager.h"
#include "DeviceControlModule/electric/module_electrical_manager.h"
#include "AxisCardModule/interface/hardware_interface.h"

namespace RTOSDevControlModule {
namespace core {

/// 逻辑轴绑定项：逻辑轴 GUID -> (运控卡 GUID, 物理轴号)。
/// 对应 C# logicAxisesPhysicalAxisBindInfo + 轴所在卡信息。
struct LogicalAxisBinding {
    std::string axisGuid;    // 逻辑轴 GUID（CommandParam.LogicAxis）
    std::string cardGuid;    // 所在运控卡 GUID
    int axisIndex = 0;       // 卡上物理轴号
};

/// 解析后的轴目标
struct AxisTarget {
    electric::AxisCardDriver* card = nullptr;
    hal::IAxisControl* iface = nullptr;
    std::string cardGuid;
    std::string axisGuid;    // 逻辑轴 GUID（卡驱动 execCmd 按此寻址）
    int axisIndex = 0;
};

/// 轴锁 RAII（对应 AxisControlCmdBase.LockAxis/UnLockAxis）
class AxisLockGuard {
public:
    AxisLockGuard(electric::AxisLockManager& mgr, std::string card, int axis)
        : mgr_(mgr), card_(std::move(card)), axis_(axis), held_(false) {}
    ~AxisLockGuard() { if (held_) mgr_.unlock(card_, axis_); }

    bool tryLock() { held_ = mgr_.lock(card_, axis_); return held_; }
    bool held() const { return held_; }

private:
    electric::AxisLockManager& mgr_;
    std::string card_;
    int axis_;
    bool held_;
};

class DevControlContext {
public:
    DevControlContext(electric::ModuleElectricalManager* electrical,
                      electric::AxisLockManager* locks)
        : electrical_(electrical), locks_(locks) {}

    // ---- 逻辑轴绑定表（运行前由电气配置装载）----
    void bindAxis(const LogicalAxisBinding& b) { axisBindings_[b.axisGuid] = b; }
    void clearAxisBindings() { axisBindings_.clear(); }

    /// 依据当前电气层全部卡/轴重建"逻辑轴 GUID -> (卡, 物理轴号)"绑定表。
    /// 增量注册新卡后调用，使新轴立即可被业务指令寻址。
    void reloadAxisBindings() {
        axisBindings_.clear();
        if (!electrical_) return;
        for (electric::AxisCardDriver* card : electrical_->snapshotCards()) {
            for (const auto& ax : card->axes()) {
                LogicalAxisBinding b;
                b.axisGuid = ax.axisGuid;
                b.cardGuid = card->guid();
                b.axisIndex = ax.axisIndex;
                axisBindings_[b.axisGuid] = b;
            }
        }
    }

    /// 当前逻辑轴绑定表条目数（初始化自检打印用）
    std::size_t axisBindingCount() const { return axisBindings_.size(); }

    /// 逻辑轴 GUID -> 轴目标。返回 false 表示无绑定。
    bool resolveLogicalAxis(const std::string& logicalAxisGuid, AxisTarget& out) const {
        auto it = axisBindings_.find(logicalAxisGuid);
        if (it == axisBindings_.end()) {
            // 退化：直接当作电气层轴 GUID/别名跨卡查找
            std::string cardGuid;
            int idx = 0;
            if (electrical_ && electrical_->tryGetLogicalAxis(logicalAxisGuid, cardGuid, idx)) {
                return fillByCard(cardGuid, idx, logicalAxisGuid, out);
            }
            return false;
        }
        const LogicalAxisBinding& b = it->second;
        return fillByCard(b.cardGuid, b.axisIndex, b.axisGuid, out);
    }

    /// 为逻辑轴加锁（失败返回 nullptr）。对应 LockAxis。
    std::unique_ptr<AxisLockGuard> lockLogicalAxis(const std::string& logicalAxisGuid,
                                                   const AxisTarget& t) {
        (void)logicalAxisGuid;  // 锁按"卡+物理轴"持有；GUID 仅用于语义对齐
        if (!locks_) return nullptr;
        auto g = std::make_unique<AxisLockGuard>(*locks_, t.cardGuid, t.axisIndex);
        if (!g->tryLock()) return nullptr;
        return g;
    }

    // ---- 运控卡（卡驱动共同落点）----
    electric::ModuleElectricalManager* electrical() const { return electrical_; }

    /// 电气配置变更通知（增量注册卡/设备/视觉后由系统配置命令触发）：
    /// 执行器注入"重建逻辑轴绑定表"动作。
    using ElectricalChangedHandler = std::function<void()>;
    void setElectricalChangedHandler(ElectricalChangedHandler h) { onChanged_ = std::move(h); }
    void notifyElectricalChanged() { if (onChanged_) onChanged_(); }

    /// 取第一张运控卡（多轴插补 / CategoryA 命令默认作用于主卡）
    electric::AxisCardDriver* primaryCard() const {
        if (!electrical_) return nullptr;
        auto cards = electrical_->snapshotCards();
        return cards.empty() ? nullptr : cards.front();
    }

    // ---- IO 点位（逻辑 IO GUID -> 设备通道）----
    bool resolveIo(const std::string& ioGuid,
                   electric::DeviceDriver*& dev,
                   hal::IoChannelInfo& ch) const {
        std::string deviceGuid;
        if (!electrical_) return false;
        if (!electrical_->tryGetIoChannel(ioGuid, deviceGuid, ch)) return false;
        dev = electrical_->tryGetDevice(deviceGuid);
        return dev != nullptr;
    }

    // ---- 视觉 ----
    electric::VisionDriver* resolveVision(const std::string& visionGuid) const {
        return electrical_ ? electrical_->tryGetVision(visionGuid) : nullptr;
    }

private:
    bool fillByCard(const std::string& cardGuid, int axisIndex,
                    const std::string& axisGuid, AxisTarget& out) const {
        if (!electrical_) return false;
        electric::AxisCardDriver* card = electrical_->tryGetCard(cardGuid);
        if (!card) return false;
        out.card = card;
        out.iface = card->iface();
        out.cardGuid = cardGuid;
        out.axisGuid = axisGuid;   // 卡驱动 execCmd 按轴 GUID 寻址
        out.axisIndex = axisIndex;
        return out.iface != nullptr;
    }

    electric::ModuleElectricalManager* electrical_;
    electric::AxisLockManager* locks_;
    std::map<std::string, LogicalAxisBinding> axisBindings_;
    ElectricalChangedHandler onChanged_;
};

}  // namespace core
}  // namespace RTOSDevControlModule
