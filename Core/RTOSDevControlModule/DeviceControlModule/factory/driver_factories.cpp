// ============================================================================
// 工厂层实现：按"接口注册表 -> 平台兜底"的顺序解析硬件接口实现，
// 再创建并装配驱动对象（轴表随卡一起装入）。
//
// 所有权：maker/兜底返回的接口实例（new 出来）所有权立即转交给工厂，
// 由工厂统一持有；驱动对象只保存非所有权裸指针。
// ============================================================================

#include "DeviceControlModule/factory/driver_factories.h"

#include "CommonModule/os/os_diag.h"
#include "DeviceControlModule/electric/driver_objects.h"

namespace RTOSDevControlModule {
namespace electric {

// ------------------------------ 运控卡工厂 --------------------------------
hal::IAxisControl*
AxisCardDriverFactory::resolveInterface(const AxisCardCfg& cfg) {
    auto it = makers_.find(cfg.cardType);
    if (it != makers_.end() && it->second) {
        std::unique_ptr<hal::IAxisControl> p(it->second(cfg));
        if (!p) {
            RTOSDEV_DIAG("[INIT]   axis iface: type=%s registry hit but null\n",
                         cfg.cardType.c_str());
            return nullptr;
        }
        hal::IAxisControl* raw = p.get();
        owned_.push_back(std::move(p));
        RTOSDEV_DIAG("[INIT]   axis iface: type=%s source=registry\n",
                     cfg.cardType.c_str());
        return raw;
    }
    if (fallback_) {
        std::unique_ptr<hal::IAxisControl> p(fallback_(cfg));
        if (!p) {
            RTOSDEV_DIAG("[INIT]   axis iface: type=%s fallback failed\n",
                         cfg.cardType.c_str());
            return nullptr;
        }
        hal::IAxisControl* raw = p.get();
        owned_.push_back(std::move(p));
        RTOSDEV_DIAG("[INIT]   axis iface: type=%s source=platform-fallback\n",
                     cfg.cardType.c_str());
        return raw;
    }
    RTOSDEV_DIAG("[INIT]   axis iface: type=%s source=NONE (register interface first)\n",
                 cfg.cardType.c_str());
    return nullptr;
}

std::shared_ptr<AxisCardDriver>
AxisCardDriverFactory::create(const AxisCardCfg& cfg) {
    hal::IAxisControl* iface = resolveInterface(cfg);
    if (!iface) return nullptr;
    auto drv = std::make_shared<AxisCardDriver>(cfg.cardGuid, cfg.cardName, iface);
    for (const auto& ax : cfg.axes) drv->addAxis(ax);
    return drv;
}

// ------------------------------ 设备工厂 ----------------------------------
hal::IAnalogStateIOBase*
DeviceDriverFactory::resolveInterface(const DeviceCfg& cfg) {
    auto it = makers_.find(cfg.deviceType);
    if (it != makers_.end() && it->second) {
        std::unique_ptr<hal::IAnalogStateIOBase> p(it->second(cfg));
        if (!p) {
            RTOSDEV_DIAG("[INIT]   device iface: type=%s registry hit but null\n",
                         cfg.deviceType.c_str());
            return nullptr;
        }
        hal::IAnalogStateIOBase* raw = p.get();
        owned_.push_back(std::move(p));
        RTOSDEV_DIAG("[INIT]   device iface: type=%s source=registry\n",
                     cfg.deviceType.c_str());
        return raw;
    }
    if (fallback_) {
        std::unique_ptr<hal::IAnalogStateIOBase> p(fallback_(cfg));
        if (!p) {
            RTOSDEV_DIAG("[INIT]   device iface: type=%s fallback failed\n",
                         cfg.deviceType.c_str());
            return nullptr;
        }
        hal::IAnalogStateIOBase* raw = p.get();
        owned_.push_back(std::move(p));
        RTOSDEV_DIAG("[INIT]   device iface: type=%s source=platform-fallback\n",
                     cfg.deviceType.c_str());
        return raw;
    }
    RTOSDEV_DIAG("[INIT]   device iface: type=%s source=NONE (register interface first)\n",
                 cfg.deviceType.c_str());
    return nullptr;
}

std::shared_ptr<DeviceDriver>
DeviceDriverFactory::create(const DeviceCfg& cfg) {
    hal::IAnalogStateIOBase* iface = resolveInterface(cfg);
    if (!iface) return nullptr;
    return std::make_shared<DeviceDriver>(cfg.deviceGuid, cfg.deviceName, iface);
}

// ------------------------------ 视觉工厂 ----------------------------------
hal::IVisionDriver*
VisionDriverFactory::resolveInterface(const VisionCfg& cfg) {
    auto it = makers_.find(cfg.visionType);
    if (it != makers_.end() && it->second) {
        std::unique_ptr<hal::IVisionDriver> p(it->second(cfg));
        if (!p) {
            RTOSDEV_DIAG("[INIT]   vision iface: type=%s registry hit but null\n",
                         cfg.visionType.c_str());
            return nullptr;
        }
        hal::IVisionDriver* raw = p.get();
        owned_.push_back(std::move(p));
        RTOSDEV_DIAG("[INIT]   vision iface: type=%s source=registry\n",
                     cfg.visionType.c_str());
        return raw;
    }
    if (fallback_) {
        std::unique_ptr<hal::IVisionDriver> p(fallback_(cfg));
        if (!p) {
            RTOSDEV_DIAG("[INIT]   vision iface: type=%s fallback failed\n",
                         cfg.visionType.c_str());
            return nullptr;
        }
        hal::IVisionDriver* raw = p.get();
        owned_.push_back(std::move(p));
        RTOSDEV_DIAG("[INIT]   vision iface: type=%s source=platform-fallback\n",
                     cfg.visionType.c_str());
        return raw;
    }
    RTOSDEV_DIAG("[INIT]   vision iface: type=%s source=NONE (register interface first)\n",
                 cfg.visionType.c_str());
    return nullptr;
}

std::shared_ptr<VisionDriver>
VisionDriverFactory::create(const VisionCfg& cfg) {
    hal::IVisionDriver* iface = resolveInterface(cfg);
    if (!iface) return nullptr;
    return std::make_shared<VisionDriver>(cfg.visionGuid, cfg.visionName, iface);
}

}  // namespace electric
}  // namespace RTOSDevControlModule
