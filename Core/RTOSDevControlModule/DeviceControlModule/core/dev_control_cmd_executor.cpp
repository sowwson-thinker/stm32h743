#include "DeviceControlModule/core/dev_control_cmd_executor.h"

#include <exception>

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
    registerMotionCommands(plugins_);
    registerIoCommands(plugins_);
    registerVisionCommands(plugins_);
    registerRfidCommands(plugins_);
    registerSystemConfigCommands(plugins_);
}

void DevControlCmdExecutor::execDevControlCmd(const std::string& cmdId,
                                              const gf::ParamValueList& param,
                                              gf::ParamValueList& resp) {
    std::unique_ptr<IDevControlCmd> cmd;
    try {
        cmd = plugins_.create(cmdId);
    } catch (const std::exception& ex) {
        resp.setError(std::string("指令创建异常: ") + ex.what());
        return;
    }

    if (!cmd) {
        // 对应 G5 BasicRobot.CreateSerialPortDeviceCommand 抛 NotImplementedException
        resp.setError("未实现或未注册的设备控制指令: " + cmdId);
        return;
    }

    try {
        cmd->execute(*context_, param, resp);
    } catch (const std::exception& ex) {
        resp.setError(std::string("指令执行异常: ") + ex.what());
    } catch (...) {
        resp.setError("指令执行发生未知异常");
    }
}

}  // namespace core
}  // namespace RTOSDevControlModule
