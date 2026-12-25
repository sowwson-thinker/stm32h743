#pragma once

// ============================================================================
// 工厂层（对应架构图蓝色六边形）
//   MotionCardDriverFactory —— 运控卡驱动工厂对象
//   DeviceDriverFactory     —— 设备驱动工厂对象
//   VisionDriverFactory     —— 视觉分析工厂对象
//
// 可扩展性（对应需求 4/5）：
//   * 工厂内建"接口注册表"：任何模块/设备都能用 registerInterface(type, maker)
//     把一种新型号的"硬件接口实现（绿色圆形）"注册进来，工厂随后只凭电气配置
//     里的类型字符串即可创建对应驱动对象。换新运控卡 / 新增一种设备，不需要
//     改命令层与工厂代码，只需：①注册一次该类型的接口实现；②下发该卡的配置。
//   * 注册表优先；查不到时再走平台兜底 supplier（板级 HardwarePlatform 装配）。
//   * 工厂对外只暴露驱动对象（红色八边形），把"用什么芯片"与"命令怎么执行"
//     彻底解耦：真机装配 STM32 实现，仿真装配虚拟实现，命令层完全不变。
//
// 生命周期约定：maker 返回的接口实例指针所有权交给工厂，由工厂统一持有；
// 驱动对象只保存非所有权裸指针。
// ============================================================================

#include <functional>
#include <map>
#include <memory>
#include <string>
#include <vector>

#include "MotionCardModule/interface/hardware_interface.h"

namespace RTOSDevControlModule {
namespace electric {

class MotionCardDriver;
class DeviceDriver;
class VisionDriver;
struct AxisInfo;

// ---- 电气配置项（对应 ImeConfigDataManager 里的卡片/设备/轴/IO 配置）----
struct MotionCardCfg {
    std::string cardGuid;
    std::string cardName;
    std::string cardType;          // 硬件类型，工厂据此选接口实现
    std::vector<AxisInfo> axes;

    // 注意：这里不携带任何"硬件通信方式"（总线）参数。
    // 本项目走哪条总线、从站号 / 窗口参数 / 脉冲当量，全部由装配期的项目配置
    // （DeviceControlModule/config/project_wiring.hpp 接线表 + project_parts.hpp 编译开关）决定；
    // 设备控制指令只落到统一接口，不参与选择通信方式。
};

struct DeviceCfg {
    std::string deviceGuid;
    std::string deviceName;
    std::string deviceType;
};

struct VisionCfg {
    std::string visionGuid;
    std::string visionName;
    std::string visionType;
};

// 接口提供函数：拿到完整配置（含 GUID / 轴表），创建具体硬件接口实现。
using MotionInterfaceMaker =
    std::function<hal::IMotionCardInterface*(const MotionCardCfg&)>;
using DeviceInterfaceMaker =
    std::function<hal::IDeviceInterface*(const DeviceCfg&)>;
using VisionInterfaceMaker =
    std::function<hal::IVisionInterface*(const VisionCfg&)>;

// 平台兜底：注册表未命中时向板级硬件平台要接口实现。
using MotionInterfaceSupplier = MotionInterfaceMaker;
using DeviceInterfaceSupplier = DeviceInterfaceMaker;
using VisionInterfaceSupplier = VisionInterfaceMaker;

/// 运控卡驱动工厂对象
class MotionCardDriverFactory {
public:
    MotionCardDriverFactory() = default;
    explicit MotionCardDriverFactory(MotionInterfaceSupplier fallback)
        : fallback_(std::move(fallback)) {}

    /// 注册一种运控卡型号的接口实现（任意模块/设备均可调用，运行期可扩展）。
    void registerInterface(const std::string& cardType, MotionInterfaceMaker maker) {
        makers_[cardType] = std::move(maker);
    }
    bool isInterfaceRegistered(const std::string& cardType) const {
        return makers_.find(cardType) != makers_.end();
    }
    void setFallback(MotionInterfaceSupplier fallback) { fallback_ = std::move(fallback); }

    /// 创建一张卡驱动；注册表与兜底都取不到接口时返回 nullptr（初始化失败分支）。
    std::shared_ptr<MotionCardDriver> create(const MotionCardCfg& cfg);

private:
    hal::IMotionCardInterface* resolveInterface(const MotionCardCfg& cfg);
    std::map<std::string, MotionInterfaceMaker> makers_;
    MotionInterfaceSupplier fallback_;
    std::vector<std::unique_ptr<hal::IMotionCardInterface>> owned_;
};

/// 设备驱动工厂对象
class DeviceDriverFactory {
public:
    DeviceDriverFactory() = default;
    explicit DeviceDriverFactory(DeviceInterfaceSupplier fallback)
        : fallback_(std::move(fallback)) {}

    void registerInterface(const std::string& deviceType, DeviceInterfaceMaker maker) {
        makers_[deviceType] = std::move(maker);
    }
    bool isInterfaceRegistered(const std::string& deviceType) const {
        return makers_.find(deviceType) != makers_.end();
    }
    void setFallback(DeviceInterfaceSupplier fallback) { fallback_ = std::move(fallback); }

    std::shared_ptr<DeviceDriver> create(const DeviceCfg& cfg);

private:
    hal::IDeviceInterface* resolveInterface(const DeviceCfg& cfg);
    std::map<std::string, DeviceInterfaceMaker> makers_;
    DeviceInterfaceSupplier fallback_;
    std::vector<std::unique_ptr<hal::IDeviceInterface>> owned_;
};

/// 视觉分析工厂对象
class VisionDriverFactory {
public:
    VisionDriverFactory() = default;
    explicit VisionDriverFactory(VisionInterfaceSupplier fallback)
        : fallback_(std::move(fallback)) {}

    void registerInterface(const std::string& visionType, VisionInterfaceMaker maker) {
        makers_[visionType] = std::move(maker);
    }
    bool isInterfaceRegistered(const std::string& visionType) const {
        return makers_.find(visionType) != makers_.end();
    }
    void setFallback(VisionInterfaceSupplier fallback) { fallback_ = std::move(fallback); }

    std::shared_ptr<VisionDriver> create(const VisionCfg& cfg);

private:
    hal::IVisionInterface* resolveInterface(const VisionCfg& cfg);
    std::map<std::string, VisionInterfaceMaker> makers_;
    VisionInterfaceSupplier fallback_;
    std::vector<std::unique_ptr<hal::IVisionInterface>> owned_;
};

}  // namespace electric
}  // namespace RTOSDevControlModule
