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

#include "CommonModule/os/os_diag.h"
#include "DeviceControlModule/app/dev_control_module_mng.h"
#include "DeviceControlModule/config/project_assembly.h"
#include "AxisCardModule/interface/hardware_platform.h"
#include "AxisCardModule/platform/sim/bus_hardware.h"
#include "AxisCardModule/platform/sim/virtual_hardware.h"

namespace RTOSDevControlModule {
namespace host {

inline std::shared_ptr<hal::HardwarePlatform> makeVirtualHardwarePlatform() {
    auto p = std::make_shared<hal::HardwarePlatform>();
    p->registerAxisType("STEP_PULSE",
        [](const std::string&, const std::string& guid) -> hal::IAxisControl* {
            return new VirtualAxisControl(guid, 2);
        });
    p->registerDeviceType("GKG_IO",
        [](const std::string&, const std::string&) -> hal::IAnalogStateIOBase* {
            return new VirtualAnalogStateIO("DEV-G5-0001");
        });
    p->registerVisionType("VIRTUAL_VISION",
        [](const std::string&, const std::string&) -> hal::IVisionDriver* {
            return new VirtualVisionDriver();
        });
    return p;
}

inline std::unique_ptr<app::DevControlModuleMng> makeVirtualModule() {
    core::DevControlModuleCfg cfg;
    cfg.moduleName = "DevControlModule";

    RTOSDEV_DIAG("[INIT] ---- host(virtual) platform build begin ----\n");
    RTOSDEV_DIAG("[INIT] platform types registered: STEP_PULSE / GKG_IO / VIRTUAL_VISION\n");
    RTOSDEV_DIAG("[INIT] module cfg: name=%s listenPort=%d\n",
                 cfg.moduleName.c_str(), cfg.listenPort);

    // 电气形态全部来自项目配置的接线表（装配期决定）：
    // 接哪些卡 / 设备 / 视觉、各自的轴表、每张卡走哪条硬件通信方式，
    // 都由 DeviceControlModule/config/project_wiring.hpp 声明，编译期按 project_parts.hpp 裁剪。
    electric::ModuleElectricalCfg ec = project::buildWiringCfg();
    RTOSDEV_DIAG("[INIT] wiring parsed: cards=%u devices=%u visions=%u\n",
                 static_cast<unsigned>(ec.cards.size()),
                 static_cast<unsigned>(ec.devices.size()),
                 static_cast<unsigned>(ec.visions.size()));
    for (int i = 0; i < project::kAxisCardCount; ++i) {
        const project::CardWiring& w = project::kAxisCards[i];
        if (w.guid == nullptr) continue;
        RTOSDEV_DIAG("[INIT]   wiring card: guid=%s type=%s bus=%s node=%d axes=%d\n",
                     w.guid, w.type ? w.type : "?", project::busName(w.bus),
                     w.node, w.axisCount);
    }

    auto module = std::make_unique<app::DevControlModuleMng>(
        cfg, makeVirtualHardwarePlatform(), ec);
    // 装配期注册：接线表里"走总线的卡型号 -> 接口实现"，须在 init 之前完成。
    // 运行期的设备控制指令只落到统一接口，不再携带、也不决定通信方式。
    project::registerWiringInterfaces(module.get());
    RTOSDEV_DIAG("[INIT] wiring interfaces registered (bus cards)\n");
    std::string err;
    bool ok = module->init(err);
    RTOSDEV_DIAG("[INIT] module->init ret=%s err=%s\n", ok ? "true" : "false", err.c_str());
    if (ok) {
        RTOSDEV_DIAG("[INIT] ---- host(virtual) platform build done (OK) ----\n");
    }
    return module;
}

}  // namespace host
}  // namespace RTOSDevControlModule

#endif  // RTOSDEV_HOST_PLATFORM_BUILD_H
