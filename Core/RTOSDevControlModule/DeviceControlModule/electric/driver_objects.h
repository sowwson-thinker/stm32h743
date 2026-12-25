#pragma once

// ============================================================================
// 驱动对象层（对应架构图中间红色八边形）
//   MotionCardDriver —— 运控卡驱动对象：封装一张运控卡及其轴
//   DeviceDriver     —— 设备驱动对象：封装一台 IO/过程量设备
//   VisionDriver     —— 视觉分析对象：封装一台视觉设备
//
// 驱动对象持有"接口"（绿色圆形）指针，向上被"工厂对象"（蓝色六边形）创建、
// 被"模块电气管理对象"持有。驱动对象是无状态句柄管理 + 接口转发层，
// 这样真机与仿真可以注入不同接口实现而命令层完全不变。
// ============================================================================

#include <map>
#include <string>
#include <vector>

#include "MotionCardModule/interface/hardware_interface.h"

namespace RTOSDevControlModule {
namespace electric {

// ---- 轴/IO 的逻辑信息（对应 C# AxisInfo / IOConfig）----
struct AxisInfo {
    std::string axisGuid;    // 轴逻辑 GUID（上位机以此寻址）
    std::string alias;       // 轴别名（运行时别名映射）
    int axisIndex = 0;       // 在卡上的物理轴号
};

/// 运控卡驱动对象
class MotionCardDriver {
public:
    MotionCardDriver(std::string cardGuid, std::string cardName,
                     hal::IMotionCardInterface* iface)
        : cardGuid_(std::move(cardGuid)), cardName_(std::move(cardName)), iface_(iface) {}

    const std::string& guid() const { return cardGuid_; }
    const std::string& name() const { return cardName_; }
    hal::IMotionCardInterface* iface() const { return iface_; }

    // 轴表（由电气配置初始化）
    void addAxis(const AxisInfo& info) { axes_.push_back(info); }
    const std::vector<AxisInfo>& axes() const { return axes_; }

    bool resolveAxis(const std::string& axisGuid, int& outIndex) const {
        for (const auto& a : axes_) {
            if (a.axisGuid == axisGuid || a.alias == axisGuid) {
                outIndex = a.axisIndex;
                return true;
            }
        }
        return false;
    }

private:
    std::string cardGuid_;
    std::string cardName_;
    hal::IMotionCardInterface* iface_;
    std::vector<AxisInfo> axes_;
};

/// 设备驱动对象（IO / 过程量）
class DeviceDriver {
public:
    DeviceDriver(std::string deviceGuid, std::string deviceName,
                 hal::IDeviceInterface* iface)
        : guid_(std::move(deviceGuid)), name_(std::move(deviceName)), iface_(iface) {}

    const std::string& guid() const { return guid_; }
    const std::string& name() const { return name_; }
    hal::IDeviceInterface* iface() const { return iface_; }

    bool resolveIo(const std::string& ioGuid, hal::IoChannelInfo& out) const {
        if (!iface_) return false;
        for (const auto& ch : iface_->ioChannels()) {
            if (ch.guid == ioGuid) { out = ch; return true; }
        }
        return false;
    }

private:
    std::string guid_;
    std::string name_;
    hal::IDeviceInterface* iface_;
};

/// 视觉分析对象
class VisionDriver {
public:
    VisionDriver(std::string visionGuid, std::string visionName,
                 hal::IVisionInterface* iface)
        : guid_(std::move(visionGuid)), name_(std::move(visionName)), iface_(iface) {}

    const std::string& guid() const { return guid_; }
    const std::string& name() const { return name_; }
    hal::IVisionInterface* iface() const { return iface_; }

private:
    std::string guid_;
    std::string name_;
    hal::IVisionInterface* iface_;
};

}  // namespace electric
}  // namespace RTOSDevControlModule
