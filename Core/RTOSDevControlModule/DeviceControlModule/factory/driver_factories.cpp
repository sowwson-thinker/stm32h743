// ============================================================================
// 工厂层实现：按"接口注册表 -> 平台兜底"的顺序解析硬件接口实现，
// 再创建并装配驱动对象（轴表随卡一起装入）。
//
// 所有权：maker/兜底返回的接口实例（new 出来）所有权立即转交给工厂，
// 由工厂统一持有；驱动对象只保存非所有权裸指针。
// ============================================================================

#include "DeviceControlModule/factory/driver_factories.h"

#include "DeviceControlModule/electric/driver_objects.h"

namespace RTOSDevControlModule {
namespace electric {

// ------------------------------ 运控卡工厂 --------------------------------
hal::IMotionCardInterface*
MotionCardDriverFactory::resolveInterface(const MotionCardCfg& cfg) {
    auto it = makers_.find(cfg.cardType);
    if (it != makers_.end() && it->second) {
        std::unique_ptr<hal::IMotionCardInterface> p(it->second(cfg));
        if (!p) return nullptr;
        hal::IMotionCardInterface* raw = p.get();
        owned_.push_back(std::move(p));
        return raw;
    }
    if (fallback_) {
        std::unique_ptr<hal::IMotionCardInterface> p(fallback_(cfg));
        if (!p) return nullptr;
        hal::IMotionCardInterface* raw = p.get();
        owned_.push_back(std::move(p));
        return raw;
    }
    return nullptr;
}

std::shared_ptr<MotionCardDriver>
MotionCardDriverFactory::create(const MotionCardCfg& cfg) {
    hal::IMotionCardInterface* iface = resolveInterface(cfg);
    if (!iface) return nullptr;
    auto drv = std::make_shared<MotionCardDriver>(cfg.cardGuid, cfg.cardName, iface);
    for (const auto& ax : cfg.axes) drv->addAxis(ax);
    return drv;
}

// ------------------------------ 设备工厂 ----------------------------------
hal::IDeviceInterface*
DeviceDriverFactory::resolveInterface(const DeviceCfg& cfg) {
    auto it = makers_.find(cfg.deviceType);
    if (it != makers_.end() && it->second) {
        std::unique_ptr<hal::IDeviceInterface> p(it->second(cfg));
        if (!p) return nullptr;
        hal::IDeviceInterface* raw = p.get();
        owned_.push_back(std::move(p));
        return raw;
    }
    if (fallback_) {
        std::unique_ptr<hal::IDeviceInterface> p(fallback_(cfg));
        if (!p) return nullptr;
        hal::IDeviceInterface* raw = p.get();
        owned_.push_back(std::move(p));
        return raw;
    }
    return nullptr;
}

std::shared_ptr<DeviceDriver>
DeviceDriverFactory::create(const DeviceCfg& cfg) {
    hal::IDeviceInterface* iface = resolveInterface(cfg);
    if (!iface) return nullptr;
    return std::make_shared<DeviceDriver>(cfg.deviceGuid, cfg.deviceName, iface);
}

// ------------------------------ 视觉工厂 ----------------------------------
hal::IVisionInterface*
VisionDriverFactory::resolveInterface(const VisionCfg& cfg) {
    auto it = makers_.find(cfg.visionType);
    if (it != makers_.end() && it->second) {
        std::unique_ptr<hal::IVisionInterface> p(it->second(cfg));
        if (!p) return nullptr;
        hal::IVisionInterface* raw = p.get();
        owned_.push_back(std::move(p));
        return raw;
    }
    if (fallback_) {
        std::unique_ptr<hal::IVisionInterface> p(fallback_(cfg));
        if (!p) return nullptr;
        hal::IVisionInterface* raw = p.get();
        owned_.push_back(std::move(p));
        return raw;
    }
    return nullptr;
}

std::shared_ptr<VisionDriver>
VisionDriverFactory::create(const VisionCfg& cfg) {
    hal::IVisionInterface* iface = resolveInterface(cfg);
    if (!iface) return nullptr;
    return std::make_shared<VisionDriver>(cfg.visionGuid, cfg.visionName, iface);
}

}  // namespace electric
}  // namespace RTOSDevControlModule
