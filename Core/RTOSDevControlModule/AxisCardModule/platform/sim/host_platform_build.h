// ============================================================================
// 主机端仿真平台与模块装配（PC 测试用）
//   对应架构图：硬件平台 -> 三工厂 -> 模块电气管理对象 -> 模块指令执行对象
//
// 业务指令以"逻辑轴 GUID / IO 点位 GUID"寻址：
//   * 逻辑轴：AXIS-Z-0001(物理轴0) / AXIS-Y-0001(物理轴1)
//   * IO 点位：IO-OUT-0/1（输出）、IO-IN-0/1（输入）、IO-AIN-0（模拟输入）
// ============================================================================
#ifndef RTOSDEV_HOST_PLATFORM_BUILD_H
#define RTOSDEV_HOST_PLATFORM_BUILD_H

#include <memory>
#include <string>

#include "DeviceControlModule/app/dev_control_module_mng.h"
#include "DeviceControlModule/config/project_assembly.h"
#include "MotionCardModule/interface/hardware_platform.h"
#include "MotionCardModule/platform/sim/bus_hardware.h"
#include "MotionCardModule/platform/sim/virtual_hardware.h"

namespace RTOSDevControlModule {
namespace host {

inline std::shared_ptr<hal::HardwarePlatform> makeVirtualHardwarePlatform() {
    auto p = std::make_shared<hal::HardwarePlatform>();
    p->registerMotionType("STEP_PULSE",
        [](const std::string&, const std::string& guid) -> hal::IMotionCardInterface* {
            return new VirtualMotionCard(guid, 2);
        });
    p->registerDeviceType("GKG_IO",
        [](const std::string&, const std::string&) -> hal::IDeviceInterface* {
            return new VirtualDevice("DEV-G5-0001");
        });
    p->registerVisionType("VIRTUAL_VISION",
        [](const std::string&, const std::string&) -> hal::IVisionInterface* {
            return new VirtualVision();
        });
    return p;
}

inline std::unique_ptr<app::DevControlModuleMng> makeVirtualModule() {
    core::DevControlModuleCfg cfg;
    cfg.moduleName = "DevControlModule";

    // 电气形态全部来自项目配置的接线表（装配期决定）：
    // 接哪些卡 / 设备 / 视觉、各自的轴表、每张卡走哪条硬件通信方式，
    // 都由 DeviceControlModule/config/project_wiring.hpp 声明，编译期按 project_parts.hpp 裁剪。
    electric::ModuleElectricalCfg ec = project::buildWiringCfg();

    auto module = std::make_unique<app::DevControlModuleMng>(
        cfg, makeVirtualHardwarePlatform(), ec);
    // 装配期注册：接线表里"走总线的卡型号 -> 接口实现"，须在 init 之前完成。
    // 运行期的设备控制指令只落到统一接口，不再携带、也不决定通信方式。
    project::registerWiringInterfaces(module.get());
    std::string err;
    module->init(err);
    return module;
}

}  // namespace host
}  // namespace RTOSDevControlModule

#endif  // RTOSDEV_HOST_PLATFORM_BUILD_H
