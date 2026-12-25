// ============================================================================
// 设备控制 —— 系统配置指令（RTOSDevControlModule 电气配置通道，非 G5 运动业务指令）
//
// 指令：
//   QueryElectricalTopology : 查询当前卡/设备/视觉数量与 GUID 列表（只读诊断，
//                             任何形态都注册）
//   RegisterMotionCard / RegisterDevice / RegisterVision
//       —— 运行期增量装配指令：默认【裁剪掉】不注册。
//          本项目的硬件形态由装配期的项目配置决定（见 DeviceControlModule/config/project_parts.hpp
//          与 project_wiring.hpp 接线表）：接哪些卡、各自走哪条硬件通信方式，
//          都在编译期就定下来；设备控制指令只落到统一接口，不携带、也不决定通信方式。
//          仅当项目配置用 PROJECT_PART_ENABLE_RUNTIME_HW_CONFIG=1 显式打开时，
//          这三条指令才会注册，供联调期在接线表已声明过的卡/设备/视觉上做增量装配。
//
// 注意：这些指令的参数里【不存在】总线维度。卡型由 CardType 选定接口实现类，
// 该卡走哪条总线则由装配期接线表决定，命令层与电气层始终不感知总线。
// ============================================================================

#include "DeviceControlModule/config/project_parts.hpp"
#include "DeviceControlModule/core/dev_control_cmd_executor.h"
#include "DeviceControlModule/core/dev_control_cmd_ids.h"
#include "DeviceControlModule/core/idev_control_cmd.h"
#include "DeviceControlModule/electric/dev_control_callback.h"

#include <cstddef>
#include <cstdint>
#include <memory>
#include <string>

namespace RTOSDevControlModule {
namespace core {

namespace {

#if PROJECT_PART_ENABLE_RUNTIME_HW_CONFIG

// ---- 增量注册运控卡 ----
class CmdRegisterMotionCard : public IDevControlCmd {
public:
    std::string cmdId() const override { return SystemConfigCmdIDs::RegisterMotionCard; }
    void execute(DevControlContext& ctx, const gf::ParamValueList& p,
                 gf::ParamValueList& resp) override {
        electric::MotionCardCfg cfg;
        if (!p.tryGetString("CardGuid", cfg.cardGuid) || cfg.cardGuid.empty()) {
            resp.setError("缺少参数CardGuid"); return;
        }
        p.tryGetString("CardName", cfg.cardName);
        if (!p.tryGetString("CardType", cfg.cardType) || cfg.cardType.empty()) {
            resp.setError("缺少参数CardType"); return;
        }
        int axisCount = 0;
        p.tryGetInt("AxisCount", axisCount);
        for (int i = 0; i < axisCount; ++i) {
            const std::string suffix = std::to_string(i);
            std::string guid, alias;
            int index = i;
            if (!p.tryGetString("AxisGuid" + suffix, guid) || guid.empty()) continue;
            p.tryGetString("AxisAlias" + suffix, alias);
            p.tryGetInt("AxisIndex" + suffix, index);
            cfg.axes.push_back(electric::AxisInfo{guid, alias, index});
        }

        // 注意：这里不解析任何总线维度。该卡走哪条硬件通信方式、从站号 /
        // 窗口参数 / 脉冲当量，都在装配期由项目配置（项目接线表）决定。
        if (ctx.electrical()->tryGetCard(cfg.cardGuid)) {
            resp.setError("运控卡已存在: " + cfg.cardGuid); return;
        }

        std::string err;
        if (!ctx.electrical()->addCard(cfg, err)) {
            resp.setError(err.empty()
                ? ("运控卡型号接口未注册或初始化失败: " + cfg.cardType) : err);
            return;
        }

        ctx.notifyElectricalChanged();  // 刷新逻辑轴绑定表
        ctx.electrical()->callbacks().raise(
            electric::DevControlEventTopic::ConfigChanged,
            "{\"Kind\":\"MotionCard\",\"CardGuid\":\"" + cfg.cardGuid + "\"}");
        resp.setOK();
    }
};

// ---- 增量注册设备 ----
class CmdRegisterDevice : public IDevControlCmd {
public:
    std::string cmdId() const override { return SystemConfigCmdIDs::RegisterDevice; }
    void execute(DevControlContext& ctx, const gf::ParamValueList& p,
                 gf::ParamValueList& resp) override {
        electric::DeviceCfg cfg;
        if (!p.tryGetString("DeviceGuid", cfg.deviceGuid) || cfg.deviceGuid.empty()) {
            resp.setError("缺少参数DeviceGuid"); return;
        }
        p.tryGetString("DeviceName", cfg.deviceName);
        if (!p.tryGetString("DeviceType", cfg.deviceType) || cfg.deviceType.empty()) {
            resp.setError("缺少参数DeviceType"); return;
        }
        if (ctx.electrical()->tryGetDevice(cfg.deviceGuid)) {
            resp.setError("设备已存在: " + cfg.deviceGuid); return;
        }
        std::string err;
        if (!ctx.electrical()->addDevice(cfg, err)) {
            resp.setError(err.empty()
                ? ("设备型号接口未注册或初始化失败: " + cfg.deviceType) : err);
            return;
        }
        ctx.electrical()->callbacks().raise(
            electric::DevControlEventTopic::ConfigChanged,
            "{\"Kind\":\"Device\",\"DeviceGuid\":\"" + cfg.deviceGuid + "\"}");
        resp.setOK();
    }
};

// ---- 增量注册视觉 ----
class CmdRegisterVision : public IDevControlCmd {
public:
    std::string cmdId() const override { return SystemConfigCmdIDs::RegisterVision; }
    void execute(DevControlContext& ctx, const gf::ParamValueList& p,
                 gf::ParamValueList& resp) override {
        electric::VisionCfg cfg;
        if (!p.tryGetString("VisionGuid", cfg.visionGuid) || cfg.visionGuid.empty()) {
            resp.setError("缺少参数VisionGuid"); return;
        }
        p.tryGetString("VisionName", cfg.visionName);
        if (!p.tryGetString("VisionType", cfg.visionType) || cfg.visionType.empty()) {
            resp.setError("缺少参数VisionType"); return;
        }
        if (ctx.electrical()->tryGetVision(cfg.visionGuid)) {
            resp.setError("视觉设备已存在: " + cfg.visionGuid); return;
        }
        std::string err;
        if (!ctx.electrical()->addVision(cfg, err)) {
            resp.setError(err.empty()
                ? ("视觉型号接口未注册或初始化失败: " + cfg.visionType) : err);
            return;
        }
        ctx.electrical()->callbacks().raise(
            electric::DevControlEventTopic::ConfigChanged,
            "{\"Kind\":\"Vision\",\"VisionGuid\":\"" + cfg.visionGuid + "\"}");
        resp.setOK();
    }
};

#endif  // PROJECT_PART_ENABLE_RUNTIME_HW_CONFIG

// ---- 查询电气拓扑 ----
class CmdQueryElectricalTopology : public IDevControlCmd {
public:
    std::string cmdId() const override { return SystemConfigCmdIDs::QueryElectricalTopology; }
    void execute(DevControlContext& ctx, const gf::ParamValueList&,
                 gf::ParamValueList& resp) override {
        auto* em = ctx.electrical();
        resp.add("CardCount", std::to_string(em->cardCount()));
        resp.add("DeviceCount", std::to_string(em->deviceCount()));
        resp.add("VisionCount", std::to_string(em->visionCount()));
        resp.setOK();
    }
};

}  // namespace

void registerSystemConfigCommands(DevControlCmdPluginManager& pm) {
#if PROJECT_PART_ENABLE_RUNTIME_HW_CONFIG
    // 运行期硬件配置指令：仅当项目配置显式打开时才注册（默认关闭）。
    // 默认形态下硬件由装配期的项目配置决定，设备控制指令不参与选择通信方式。
    pm.registerCmd(SystemConfigCmdIDs::RegisterMotionCard,
        [] { return std::make_unique<CmdRegisterMotionCard>(); });
    pm.registerCmd(SystemConfigCmdIDs::RegisterDevice,
        [] { return std::make_unique<CmdRegisterDevice>(); });
    pm.registerCmd(SystemConfigCmdIDs::RegisterVision,
        [] { return std::make_unique<CmdRegisterVision>(); });
#endif
    // 只读诊断：查询当前电气拓扑，任何形态都注册
    pm.registerCmd(SystemConfigCmdIDs::QueryElectricalTopology,
        [] { return std::make_unique<CmdQueryElectricalTopology>(); });
}

}  // namespace core
}  // namespace RTOSDevControlModule
