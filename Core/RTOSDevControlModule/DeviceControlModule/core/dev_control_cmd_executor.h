#pragma once

// ============================================================================
// 设备控制模块指令执行对象 —— 对应架构图棕色八边形 + G5 BasicRobot
//   DevControlCmdExecutor
//
// 职责（与 G5 BasicRobot 对齐）：
//   * 持有运控卡驱动（IMotionControl 共同落点）、逻辑轴->物理轴绑定表、IO 实例；
//   * 持有参数绑定器 DevControlParamBinder（对应 C# 反射反序列化那一步），
//     负责把通讯边界收到的报文参数转成强类型 *_Param；
//   * 内置指令插件管理对象，显式注册 CategoryBasic + CategoryA 业务指令；
//   * 对外暴露唯一执行入口 execDevControlCmd()：命令ID + 强类型参数 -> 强类型响应；
//   * 未注册命令对应 C# 的 NotImplementedException，返回失败响应。
//
// 命令链内部不出现 JSON：JSON 只在通讯层进（bindParam）与出（响应序列化）。
// ============================================================================

#include <memory>
#include <string>

#include "DeviceControlModule/core/dev_control_cmd_plugin_manager.h"
#include "DeviceControlModule/core/dev_control_context.h"
#include "DeviceControlModule/electric/axis_lock_manager.h"
#include "DeviceControlModule/electric/module_electrical_manager.h"
#include "DeviceControlModule/param/dev_control_param_binder.h"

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

    /// 命令执行入口：强类型参数 -> 强类型响应对象。
    /// 命令未注册时返回一个失败响应（对应 C# NotImplementedException）。
    std::unique_ptr<DevControlCmdResponseBase>
    execDevControlCmd(const std::string& cmdId, const DevControlCmdParamBase& param);

    /// 通讯边界使用：把报文里的参数 JSON 绑定成本指令的强类型参数对象。
    /// 未注册绑定的命令返回 nullptr（调用方据此报"参数结构未知"）。
    std::unique_ptr<DevControlCmdParamBase>
    bindParam(const std::string& cmdId, const gf::Json& paramJson) const {
        return paramBinder_.bind(cmdId, paramJson);
    }

    /// 增量注册新卡/新轴后重建逻辑轴绑定表（由系统配置命令调用）。
    void rebuildAxisBindings();

    DevControlContext& context() { return *context_; }
    DevControlCmdPluginManager& plugins() { return plugins_; }
    const DevControlParamBinder& paramBinder() const { return paramBinder_; }
    /// 扩展新指令时使用：向绑定器注册自定义命令的参数绑定函数
    /// （与 plugins().registerCmd 成对调用，两条注册都显式进行）。
    DevControlParamBinder& paramBinder() { return paramBinder_; }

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
    DevControlParamBinder paramBinder_;
};

// ---- 各命令分组的显式注册（避免静态自注册）----
void registerMotionCommands(DevControlCmdPluginManager& pm);   // 单轴 + 多轴 + CategoryA
void registerIoCommands(DevControlCmdPluginManager& pm);       // SetIOOutput/GetIOInput/WaitIOInput
void registerVisionCommands(DevControlCmdPluginManager& pm);   // 视觉 10 条
void registerRfidCommands(DevControlCmdPluginManager& pm);     // RFID 3 条
void registerSystemConfigCommands(DevControlCmdPluginManager& pm);  // 电气配置增量注册

}  // namespace core
}  // namespace RTOSDevControlModule
