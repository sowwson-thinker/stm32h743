#include "DeviceControlModule/core/dev_control_cmd_executor.h"

#include "CommonModule/os/os_diag.h"

// <exception> 只在启用异常的主机构建里需要；真机 -fno-exceptions 下不引入。
#if defined(__cpp_exceptions)
#include <exception>
#endif

namespace RTOSDevControlModule {
namespace core {

DevControlCmdExecutor::DevControlCmdExecutor(
    DevControlModuleCfg cfg,
    std::shared_ptr<electric::ModuleElectricalManager> electrical)
    : cfg_(std::move(cfg)), electrical_(std::move(electrical)) {
    locks_ = std::make_unique<electric::AxisLockManager>();
    context_ = std::make_unique<DevControlContext>(electrical_.get(), locks_.get());
    context_->setElectricalChangedHandler([this] { rebuildAxisBindings(); });
    loadAxisBindings();
    registerBuiltinCommands();
    RTOSDEV_DIAG("[INIT] executor ready: cmds=%u binders=%u axisBindings=%u\n",
                 static_cast<unsigned>(plugins_.count()),
                 static_cast<unsigned>(paramBinder_.count()),
                 static_cast<unsigned>(context_->axisBindingCount()));
}

void DevControlCmdExecutor::loadAxisBindings() {
    // 由电气配置中的物理轴表，构造"逻辑轴 GUID -> (卡, 物理轴号)"绑定表。
    // 对应 G5 BasicRobot.logicAxisesPhysicalAxisBindInfo（Dictionary<Guid,int>）。
    // 约定：电气层 AxisInfo.axisGuid 即承载业务侧逻辑轴 GUID（同一张配置表）。
    context_->reloadAxisBindings();
}

void DevControlCmdExecutor::rebuildAxisBindings() {
    // 增量注册新卡/新轴后，重建逻辑轴绑定表，使新轴立即可寻址。
    context_->reloadAxisBindings();
}

void DevControlCmdExecutor::registerBuiltinCommands() {
    registerAxisCommands(plugins_);
    registerIoCommands(plugins_);
    registerVisionCommands(plugins_);
    registerRfidCommands(plugins_);
    registerSystemConfigCommands(plugins_);
    // 参数绑定器与命令表并列注册：一条指令只有"命令+绑定"两件都齐，
    // 才能从报文参数走到强类型执行（对应 C# 里反射能构造出参数对象）。
    registerBuiltinParamBinders(paramBinder_);
}

std::unique_ptr<DevControlCmdResponseBase>
DevControlCmdExecutor::execDevControlCmd(const std::string& cmdId,
                                         const DevControlCmdParamBase& param) {
    if (param.bindFailed()) {
        // 对应 C# 反射反序列化失败：不必进命令对象，直接回明确错误。
        auto failed = std::make_unique<DevControlCmdResponseBase>();
        failed->setError("参数绑定失败: " + param.bindError, -4);
        return failed;
    }

    std::unique_ptr<IDevControlCmd> cmd;
#if defined(__cpp_exceptions)
    try {
        cmd = plugins_.create(cmdId);
    } catch (const std::exception& ex) {
        auto resp = std::make_unique<DevControlCmdResponseBase>();
        resp->setError(std::string("指令创建异常: ") + ex.what(), -1);
        return resp;
    }
#else
    // 真机构建禁用异常（见 mdk_integration 的 Misc Controls: -fno-exceptions）：
    // 命令插件只做注册表查表与工厂构造，不走异常路径，直接调用即可，
    // 失败统一由下方 !cmd 分支按同一错误码返回。
    cmd = plugins_.create(cmdId);
#endif

    if (!cmd) {
        // 对应 G5 BasicRobot.CreateSerialPortDeviceCommand 抛 NotImplementedException
        auto resp = std::make_unique<DevControlCmdResponseBase>();
        resp->setError("未实现或未注册的设备控制指令: " + cmdId, -2);
        return resp;
    }

    std::unique_ptr<DevControlCmdResponseBase> resp;
#if defined(__cpp_exceptions)
    try {
        resp = cmd->execute(*context_, param);
    } catch (const std::exception& ex) {
        auto failed = std::make_unique<DevControlCmdResponseBase>();
        failed->setError(std::string("指令执行异常: ") + ex.what(), -1);
        return failed;
    } catch (...) {
        auto failed = std::make_unique<DevControlCmdResponseBase>();
        failed->setError("指令执行发生未知异常", -1);
        return failed;
    }
#else
    // 真机构建禁用异常：指令体内部各自以错误码返回，不抛异常。
    resp = cmd->execute(*context_, param);
#endif

    if (!resp) {
        auto failed = std::make_unique<DevControlCmdResponseBase>();
        failed->setError("指令未返回执行结果: " + cmdId, -3);
        return failed;
    }
    return resp;
}

}  // namespace core
}  // namespace RTOSDevControlModule
