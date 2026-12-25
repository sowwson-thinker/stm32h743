#pragma once

// ============================================================================
// 设备控制模块指令执行对象 —— 对应架构图棕色八边形 + G5 BasicRobot
//   DevControlCmdExecutor
//
// 职责（与 G5 BasicRobot 对齐）：
//   * 持有运控卡驱动（IMotionControl 共同落点）、逻辑轴->物理轴绑定表、IO 实例；
//   * 内置指令插件管理对象，显式注册 CategoryBasic + CategoryA 业务指令；
//   * 对外暴露唯一执行入口 execDevControlCmd()：命令ID + 参数表 -> 结果表；
//   * 未注册命令对应 C# 的 NotImplementedException，返回错误结果。
// ============================================================================

#include <memory>
#include <string>

#include "DeviceControlModule/core/dev_control_cmd_plugin_manager.h"
#include "DeviceControlModule/core/dev_control_context.h"
#include "DeviceControlModule/electric/axis_lock_manager.h"
#include "DeviceControlModule/electric/module_electrical_manager.h"
#include "CommonModule/param/param_list.h"

namespace RTOSDevControlModule {
namespace core {

/// 模块指令执行配置
struct DevControlModuleCfg {
    std::string moduleName = "DevControlModule";
    int listenPort = 9000;           // TCP 监听端口（POSIX/LwIP 共用）
    int axisLockTimeoutMs = 1000;    // 对应 LockAxisCommandParam(...,1000)
    int moveTimeoutMs = 60000;       // 对应 WaitAxisStopCommandParam(...,60000)
    int ioPollIntervalMs = 10;       // WaitIOInput 轮询间隔
};

class DevControlCmdExecutor {
public:
    DevControlCmdExecutor(DevControlModuleCfg cfg,
                          std::shared_ptr<electric::ModuleElectricalManager> electrical);

    /// 命令执行入口（供模块管理对象 dispatch 调用）
    void execDevControlCmd(const std::string& cmdId,
                           const gf::ParamValueList& param,
                           gf::ParamValueList& resp);

    /// 增量注册新卡/新轴后重建逻辑轴绑定表（由系统配置命令调用）。
    void rebuildAxisBindings();

    DevControlContext& context() { return *context_; }
    DevControlCmdPluginManager& plugins() { return plugins_; }

    /// 命令执行分级查询：该命令是否阻塞（会等待硬件到位）。
    /// 传输层据此决定「就地执行」还是「投递到命令任务」。
    bool isBlockingCmd(const std::string& cmdId) const {
        return plugins_.isBlocking(cmdId);
    }

private:
    void loadAxisBindings();
    void registerBuiltinCommands();

    DevControlModuleCfg cfg_;
    std::shared_ptr<electric::ModuleElectricalManager> electrical_;
    std::unique_ptr<electric::AxisLockManager> locks_;
    std::unique_ptr<DevControlContext> context_;
    DevControlCmdPluginManager plugins_;
};

// ---- 各命令分组的显式注册（避免静态自注册）----
void registerMotionCommands(DevControlCmdPluginManager& pm);   // 单轴 + 多轴 + CategoryA
void registerIoCommands(DevControlCmdPluginManager& pm);       // SetIOOutput/GetIOInput/WaitIOInput
void registerVisionCommands(DevControlCmdPluginManager& pm);   // 视觉 10 条
void registerRfidCommands(DevControlCmdPluginManager& pm);     // RFID 3 条
void registerSystemConfigCommands(DevControlCmdPluginManager& pm);  // 电气配置增量注册

}  // namespace core
}  // namespace RTOSDevControlModule
