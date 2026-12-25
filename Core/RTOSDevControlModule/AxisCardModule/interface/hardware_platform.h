#pragma once

// 硬件平台注册表：平台（STM32 / PC 仿真）在启动时把"类型 -> 接口实现构造器"
// 注册进来，三个驱动工厂的兜底 supplier 经这里取接口实例。
//
// 所有权：spawnXxx() 返回 unique_ptr，接口实例所有权移交给调用方（工厂）；
// 注册表只保存"类型 -> 构造器"映射，本身不持有已创建的接口实例，避免
// 工厂与平台双重持有。

#include <functional>
#include <map>
#include <memory>
#include <string>

#include "AxisCardModule/interface/hardware_interface.h"

namespace RTOSDevControlModule {
namespace hal {

class HardwarePlatform {
public:
    using AxisMaker = std::function<IAxisCardInterface*(const std::string& cardType,
                                                            const std::string& cardGuid)>;
    using DeviceMaker = std::function<IDeviceInterface*(const std::string& deviceType,
                                                        const std::string& deviceGuid)>;
    using VisionMaker = std::function<IVisionInterface*(const std::string& visionType,
                                                        const std::string& visionGuid)>;

    void registerAxisType(const std::string& type, AxisMaker fn) { AxisMakers_[type] = std::move(fn); }
    void registerDeviceType(const std::string& type, DeviceMaker fn) { deviceMakers_[type] = std::move(fn); }
    void registerVisionType(const std::string& type, VisionMaker fn) { visionMakers_[type] = std::move(fn); }

    bool hasAxisType(const std::string& type) const { return AxisMakers_.count(type) != 0; }
    bool hasDeviceType(const std::string& type) const { return deviceMakers_.count(type) != 0; }
    bool hasVisionType(const std::string& type) const { return visionMakers_.count(type) != 0; }

    std::unique_ptr<IAxisCardInterface> spawnAxis(const std::string& type,
                                                      const std::string& guid) {
        auto it = AxisMakers_.find(type);
        if (it == AxisMakers_.end()) return nullptr;
        return std::unique_ptr<IAxisCardInterface>(it->second(type, guid));
    }
    std::unique_ptr<IDeviceInterface> spawnDevice(const std::string& type,
                                                  const std::string& guid) {
        auto it = deviceMakers_.find(type);
        if (it == deviceMakers_.end()) return nullptr;
        return std::unique_ptr<IDeviceInterface>(it->second(type, guid));
    }
    std::unique_ptr<IVisionInterface> spawnVision(const std::string& type,
                                                  const std::string& guid) {
        auto it = visionMakers_.find(type);
        if (it == visionMakers_.end()) return nullptr;
        return std::unique_ptr<IVisionInterface>(it->second(type, guid));
    }

private:
    std::map<std::string, AxisMaker> AxisMakers_;
    std::map<std::string, DeviceMaker> deviceMakers_;
    std::map<std::string, VisionMaker> visionMakers_;
};

}  // namespace hal
}  // namespace RTOSDevControlModule
