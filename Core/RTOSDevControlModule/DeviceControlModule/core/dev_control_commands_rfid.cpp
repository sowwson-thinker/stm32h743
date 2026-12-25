// ============================================================================
// 设备控制业务指令 —— RFID 类（对应 G5 GKG.Robot.Basic/设备控制命令/RFID，共 3 条）
//   ConnectRFID : 确认指定设备地址的读头在线可通信
//   ReadRFID    : 读标签内存寄存器（原始字节）
//   WriteRFID   : 写标签内存寄存器（原始字节）
//
// G5 中这些命令由电气管理创建并连接好的"串口设备对象"实现，BasicRobot 通过
// CreateSerialPortDeviceCommand 路由到该设备（ISerialPortDevice.CreateCommand）。
// 本控制板未挂载 RFID 读头时，命令仍注册进插件表（保证指令集完整、上位机能得到
// 明确应答），执行时返回"未配置RFID读头"；真机接入串口读头后，在此把调用转发给
// 对应串口设备驱动即可，命令 ID 与参数结构保持不变。
// ============================================================================

#include <memory>
#include <string>

#include "DeviceControlModule/core/dev_control_cmd_executor.h"
#include "DeviceControlModule/core/dev_control_cmd_ids.h"
#include "DeviceControlModule/core/idev_control_cmd.h"

namespace RTOSDevControlModule {
namespace core {

namespace {

// 预留：未来按 DeviceAddress 从电气管理取 RFID 串口设备。当前平台无该设备类型。
bool rfidAvailable(DevControlContext&) {
    // 设备工厂尚未注册 rfid 类型（硬件平台未接读头）。
    return false;
}

class CmdConnectRFID : public IDevControlCmd {
public:
    std::string cmdId() const override { return DevControlCmdIDs::ConnectRFID; }
    void execute(DevControlContext& ctx, const gf::ParamValueList& p,
                 gf::ParamValueList& resp) override {
        int addr = 0;
        p.tryGetInt("DeviceAddress", addr);
        if (!rfidAvailable(ctx)) {
            // 对应 ConnectRFID_Response.Success=false + ErrorMessage
            resp.setError("未配置RFID读头，无法连接，设备地址:" + std::to_string(addr));
            return;
        }
        resp.setOK();
        resp.set("Success", "true");
    }
};

class CmdReadRFID : public IDevControlCmd {
public:
    std::string cmdId() const override { return DevControlCmdIDs::ReadRFID; }
    void execute(DevControlContext& ctx, const gf::ParamValueList& p,
                 gf::ParamValueList& resp) override {
        int addr = 0, count = 0;
        p.tryGetInt("DeviceAddress", addr);
        p.tryGetInt("RegisterCount", count);
        if (count <= 0) { resp.setError("RegisterCount必须大于0"); return; }
        if (!rfidAvailable(ctx)) {
            resp.setError("未配置RFID读头，无法读取，设备地址:" + std::to_string(addr));
            return;
        }
        resp.setOK();
    }
};

class CmdWriteRFID : public IDevControlCmd {
public:
    std::string cmdId() const override { return DevControlCmdIDs::WriteRFID; }
    void execute(DevControlContext& ctx, const gf::ParamValueList& p,
                 gf::ParamValueList& resp) override {
        int addr = 0, count = 0;
        p.tryGetInt("DeviceAddress", addr);
        p.tryGetInt("RegisterCount", count);
        if (count <= 0) { resp.setError("RegisterCount必须大于0"); return; }
        if (!rfidAvailable(ctx)) {
            resp.setError("未配置RFID读头，无法写入，设备地址:" + std::to_string(addr));
            return;
        }
        resp.setOK();
    }
};

template <typename T>
void regRfid(DevControlCmdPluginManager& pm) {
    pm.registerCmd(T{}.cmdId(), []() -> std::unique_ptr<IDevControlCmd> {
        return std::make_unique<T>();
    });
}

}  // namespace

void registerRfidCommands(DevControlCmdPluginManager& pm) {
    regRfid<CmdConnectRFID>(pm);
    regRfid<CmdReadRFID>(pm);
    regRfid<CmdWriteRFID>(pm);
}

}  // namespace core
}  // namespace RTOSDevControlModule
