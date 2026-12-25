#pragma once

// ============================================================================
// 装配期装配（对应新增的 config 层）
//
//   * buildWiringCfg()        —— 把项目接线表翻译成整包电气配置（卡/设备/视觉）；
//   * registerWiringInterfaces() —— 把接线表里"走总线的卡型号"的接口实现注册进
//                                   工厂（须在 init 之前）；maker 按卡 GUID 查接线
//                                   声明，取该卡的总线与脉冲当量；
//   * makePlatformBusTransport() —— 平台侧总线端口（由各平台实现），把该平台该
//                                   总线的底层读写函数注入传输对象。
//
// 这样"设备控制指令 -> 统一接口 -> 虚函数实现（对应硬件）"的链路与
// "装配期按项目配置加载并裁剪通信方式"完全解耦：指令层、电气层、命令层都不感知
// 总线，也不需要运行期配置报文。
// ============================================================================

#include <memory>
#include <string>

#include "DeviceControlModule/app/dev_control_module_mng.h"
#include "DeviceControlModule/config/project_parts.hpp"
#include "DeviceControlModule/config/project_wiring.hpp"
#include "MotionCardModule/bus/bus_factory.h"
#include "MotionCardModule/cia402/cia402_motion_card.h"
#include "MotionCardModule/interface/hardware_interface.h"

namespace RTOSDevControlModule {
namespace project {

/// 平台侧总线端口：为某张卡的接线声明注入底层读写函数并构造总线传输对象。
/// 由各平台实现：
///   * 主机（PC 仿真）：底层读写落到内存对象字典模型；
///   * 真机：EtherCAT 落到 ESC 过程映像，并行总线落到 FMC 寄存器窗口。
/// 返回 nullptr 表示该通信方式未纳入本构建、或平台不支持该方式。
std::unique_ptr<hal::IBusTransport> makePlatformBusTransport(const CardWiring& wiring);

/// 按卡 GUID 查接线声明（未声明返回 nullptr）
inline const CardWiring* findCardWiring(const std::string& guid) {
    for (int i = 0; i < kMotionCardCount; ++i) {
        if (kMotionCards[i].guid != nullptr && guid == kMotionCards[i].guid)
            return &kMotionCards[i];
    }
    return nullptr;
}

/// 按卡型号查接线形态（取项目配置里该型号先声明的、走总线的接线声明）。
/// 运行期增量装配时使用：未在接线表内逐台声明的卡，沿用同型号已声明的通信方式，
/// 因此"卡走哪条总线"依旧只由项目配置决定，设备控制指令不携带总线维度。
inline const CardWiring* findCardWiringByType(const std::string& type) {
    for (int i = 0; i < kMotionCardCount; ++i) {
        const CardWiring& w = kMotionCards[i];
        if (w.guid == nullptr || w.type == nullptr) continue;
        if (w.bus == BusKind::BoardDirect) continue;
        if (type == w.type) return &w;
    }
    return nullptr;
}

/// 由接线表生成整包电气配置
inline electric::ModuleElectricalCfg buildWiringCfg() {
    electric::ModuleElectricalCfg ec;

    for (int i = 0; i < kMotionCardCount; ++i) {
        const CardWiring& w = kMotionCards[i];
        if (w.guid == nullptr) continue;
        electric::MotionCardCfg card;
        card.cardGuid = w.guid;
        card.cardName = w.name;
        card.cardType = w.type;
        int n = w.axisCount;
        if (n > 2) n = 2;
        for (int a = 0; a < n; ++a) {
            const AxisWiring& ax = w.axes[a];
            if (ax.guid == nullptr) continue;
            card.axes.push_back(electric::AxisInfo{ax.guid, ax.alias, ax.index});
        }
        ec.cards.push_back(card);
    }

    for (int i = 0; i < kDeviceCount; ++i) {
        const DeviceWiring& d = kDevices[i];
        if (d.guid == nullptr) continue;
        electric::DeviceCfg dev;
        dev.deviceGuid = d.guid;
        dev.deviceName = d.name;
        dev.deviceType = d.type;
        ec.devices.push_back(dev);
    }

    for (int i = 0; i < kVisionCount; ++i) {
        const VisionWiring& v = kVisions[i];
        if (v.guid == nullptr) continue;
        electric::VisionCfg vis;
        vis.visionGuid = v.guid;
        vis.visionName = v.name;
        vis.visionType = v.type;
        ec.visions.push_back(vis);
    }

    return ec;
}

/// 把接线表里走总线的卡型号注册进工厂（须在 init 之前调用）。
/// 同一个型号只注册一次；maker 按卡 GUID 查接线声明取总线与脉冲当量，
/// 因此同一型号的多张卡可以各走各的总线。
inline void registerWiringInterfaces(app::DevControlModuleMng* module) {
    if (module == nullptr) return;

    auto maker = [](const electric::MotionCardCfg& c) -> hal::IMotionCardInterface* {
        // 先按 GUID 精确匹配接线声明；未逐台声明时（运行期增量装配路径），
        // 按型号沿用项目配置里声明过的通信方式——总线形态仍由项目配置决定。
        const CardWiring* w = findCardWiring(c.cardGuid);
        if (w == nullptr) w = findCardWiringByType(c.cardType);
        if (w == nullptr || w->type == nullptr || c.cardType != w->type) return nullptr;
        if (w->bus == BusKind::BoardDirect) return nullptr;  // 板级直连卡由平台注册
        std::unique_ptr<hal::IBusTransport> bus = makePlatformBusTransport(*w);
        if (bus == nullptr) return nullptr;
        return new hal::Cia402MotionCard(c.cardGuid, int(c.axes.size()), std::move(bus),
                                         w->pulsePerUnit);
    };

    for (int i = 0; i < kMotionCardCount; ++i) {
        const CardWiring& w = kMotionCards[i];
        if (w.guid == nullptr || w.type == nullptr) continue;
        if (w.bus == BusKind::BoardDirect) continue;
        module->registerMotionInterface(w.type, maker);
    }
}

}  // namespace project
}  // namespace RTOSDevControlModule
