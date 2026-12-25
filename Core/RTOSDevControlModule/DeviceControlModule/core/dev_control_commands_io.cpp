// ============================================================================
// 设备控制业务指令 —— IO 类（对应 G5 GKG.Robot.Basic/设备控制命令/IO）
//   SetIOOutput : 按 IO 点位 GUID 置位输出电平
//   GetIOInput  : 按 IO 点位 GUID 读取输入电平
//   WaitIOInput : 轮询等待某输入点位到达期望电平
//
// 寻址与 C# 一致：参数携带平台 IO 表中的点位 GUID（SetIOOutput_Param.IOGuid），
// 经电气管理解析到具体设备驱动对象与物理通道（输入/输出方向）。
//
// 本轮改造：参数与响应改用 G5 强类型对象，命令体不再读 JSON 键。
// ============================================================================

#include <memory>
#include <string>

#include "CommonModule/os/os_time.h"
#include "DeviceControlModule/core/dev_control_cmd_executor.h"
#include "DeviceControlModule/core/dev_control_cmd_ids.h"
#include "DeviceControlModule/core/idev_control_cmd.h"

namespace RTOSDevControlModule {
namespace core {

namespace {

// 解析 IO 点位 GUID 到设备驱动与通道，并校验期望方向。
bool resolveIoPoint(DevControlContext& ctx,
                    const std::string& ioGuid,
                    DevControlCmdResponseBase& resp,
                    bool wantInput,
                    electric::DeviceDriver*& dev,
                    hal::IoChannelInfo& ch) {
    if (ioGuid.empty()) {
        resp.setError("缺少参数IOGuid（IO点位GUID）");
        return false;
    }
    if (!ctx.resolveIo(ioGuid, dev, ch) || !dev) {
        resp.setError("IO点位不存在: " + ioGuid);
        return false;
    }
    if (wantInput && !ch.isInput) {
        resp.setError("该IO点位不是输入通道: " + ioGuid);
        return false;
    }
    if (!wantInput && ch.isInput) {
        resp.setError("该IO点位不是输出通道: " + ioGuid);
        return false;
    }
    return true;
}

class CmdSetIOOutput : public IDevControlCmd {
public:
    std::string cmdId() const override { return DevControlCmdIDs::SetIOOutput; }

    std::unique_ptr<DevControlCmdResponseBase> execute(
        DevControlContext& ctx, const DevControlCmdParamBase& param) override {
        const auto& p = static_cast<const SetIOOutput_Param&>(param);
        auto resp = std::make_unique<SetIOOutput_Response>();

        electric::DeviceDriver* dev = nullptr;
        hal::IoChannelInfo ch;
        if (!resolveIoPoint(ctx, p.ioGuid, *resp, /*wantInput=*/false, dev, ch)) {
            return resp;
        }

        // 设备驱动对象 -> 设备接口写数字量
        int rc = dev->iface()->writeDigital(ch.channel, p.level);
        if (rc != 0) {
            resp->setError("IO输出失败，错误码:" + std::to_string(rc));
            return resp;
        }
        resp->setOK();
        return resp;
    }
};

class CmdGetIOInput : public IDevControlCmd {
public:
    std::string cmdId() const override { return DevControlCmdIDs::GetIOInput; }

    std::unique_ptr<DevControlCmdResponseBase> execute(
        DevControlContext& ctx, const DevControlCmdParamBase& param) override {
        const auto& p = static_cast<const GetIOInput_Param&>(param);
        auto resp = std::make_unique<GetIOInput_Response>();

        electric::DeviceDriver* dev = nullptr;
        hal::IoChannelInfo ch;
        if (!resolveIoPoint(ctx, p.ioGuid, *resp, /*wantInput=*/true, dev, ch)) {
            return resp;
        }

        bool level = false;
        int rc = dev->iface()->readDigital(ch.channel, true, level);
        if (rc != 0) {
            resp->setError("IO输入读取失败，错误码:" + std::to_string(rc));
            return resp;
        }
        // 对应 GetIOInput_Response.Level
        resp->level = level;
        resp->setOK();
        return resp;
    }
};

class CmdWaitIOInput : public IDevControlCmd {
public:
    std::string cmdId() const override { return DevControlCmdIDs::WaitIOInput; }
    bool blocking() const override { return true; }  // 轮询等待电平，交给命令任务

    std::unique_ptr<DevControlCmdResponseBase> execute(
        DevControlContext& ctx, const DevControlCmdParamBase& param) override {
        const auto& p = static_cast<const WaitIOInput_Param&>(param);
        auto resp = std::make_unique<WaitIOInput_Response>();

        electric::DeviceDriver* dev = nullptr;
        hal::IoChannelInfo ch;
        if (!resolveIoPoint(ctx, p.ioGuid, *resp, /*wantInput=*/true, dev, ch)) {
            return resp;
        }

        // 轮询直到电平匹配或超时。真机上 osSleepMs 让出 CPU（osDelay），
        // 主机 POSIX 实现为 std::this_thread::sleep_for。
        int waited = 0;
        bool last = false;
        for (;;) {
            if (dev->iface()->readDigital(ch.channel, true, last) == 0 && last == p.level) {
                // 对应 WaitIOInput_Response.IsMatched / LastLevel
                resp->isMatched = true;
                resp->lastLevel = last;
                resp->setOK();
                return resp;
            }
            if (waited >= p.timeoutMs) {
                // 超时不算驱动错误：Result 成功，用 IsMatched=false 表达未等到
                resp->isMatched = false;
                resp->lastLevel = last;
                resp->setOK();
                return resp;
            }
            os::sleepMs(p.pollIntervalMs);
            waited += p.pollIntervalMs;
        }
    }
};

template <typename T>
void regIo(DevControlCmdPluginManager& pm) {
    pm.registerCmd(T{}.cmdId(), []() -> std::unique_ptr<IDevControlCmd> {
        return std::make_unique<T>();
    });
}

}  // namespace

void registerIoCommands(DevControlCmdPluginManager& pm) {
    regIo<CmdSetIOOutput>(pm);
    regIo<CmdGetIOInput>(pm);
    regIo<CmdWaitIOInput>(pm);
}

}  // namespace core
}  // namespace RTOSDevControlModule
