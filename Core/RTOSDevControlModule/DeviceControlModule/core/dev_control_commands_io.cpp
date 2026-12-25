// ============================================================================
// 设备控制业务指令 —— IO 类（对应 G5 GKG.Robot.Basic/设备控制命令/IO）
//   SetIOOutput : 按 IO 点位 GUID 置位输出电平
//   GetIOInput  : 按 IO 点位 GUID 读取输入电平
//   WaitIOInput : 轮询等待某输入点位到达期望电平
//
// 寻址与 C# 一致：参数携带平台 IO 表中的点位 GUID（SetIOOutput_Param.IOGuid），
// 经电气管理解析到具体设备驱动对象与物理通道（输入/输出方向）。
// ============================================================================

#include <chrono>
#include <memory>
#include <string>
#include <thread>

#include "DeviceControlModule/core/dev_control_cmd_executor.h"
#include "DeviceControlModule/core/dev_control_cmd_ids.h"
#include "DeviceControlModule/core/idev_control_cmd.h"
#include "CommonModule/os/os_time.h"

namespace RTOSDevControlModule {
namespace core {

namespace {

// 解析 IO 点位 GUID 到设备驱动与通道，并校验期望方向。
bool resolveIoPoint(DevControlContext& ctx, const gf::ParamValueList& p,
                    gf::ParamValueList& resp, bool wantInput,
                    electric::DeviceDriver*& dev, hal::IoChannelInfo& ch) {
    std::string ioGuid;
    if (!p.tryGetString("IOGuid", ioGuid) || ioGuid.empty()) {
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
    void execute(DevControlContext& ctx, const gf::ParamValueList& p,
                 gf::ParamValueList& resp) override {
        electric::DeviceDriver* dev = nullptr;
        hal::IoChannelInfo ch;
        if (!resolveIoPoint(ctx, p, resp, /*wantInput=*/false, dev, ch)) return;

        bool level = false;
        if (!p.tryGetBool("Level", level)) {
            resp.setError("缺少参数Level"); return;
        }
        // 设备驱动对象 -> 设备接口写数字量
        int rc = dev->iface()->writeDigital(ch.channel, level);
        if (rc != 0) { resp.setError("IO输出失败，错误码:" + std::to_string(rc)); return; }
        resp.setOK();
    }
};

class CmdGetIOInput : public IDevControlCmd {
public:
    std::string cmdId() const override { return DevControlCmdIDs::GetIOInput; }
    void execute(DevControlContext& ctx, const gf::ParamValueList& p,
                 gf::ParamValueList& resp) override {
        electric::DeviceDriver* dev = nullptr;
        hal::IoChannelInfo ch;
        if (!resolveIoPoint(ctx, p, resp, /*wantInput=*/true, dev, ch)) return;

        bool level = false;
        int rc = dev->iface()->readDigital(ch.channel, true, level);
        if (rc != 0) { resp.setError("IO输入读取失败，错误码:" + std::to_string(rc)); return; }
        // 对应 GetIOInput_Response.Level
        resp.setOK();
        resp.set("Level", level ? "true" : "false");
    }
};

class CmdWaitIOInput : public IDevControlCmd {
public:
    std::string cmdId() const override { return DevControlCmdIDs::WaitIOInput; }
    bool blocking() const override { return true; }  // 轮询等待电平，交给命令任务
    void execute(DevControlContext& ctx, const gf::ParamValueList& p,
                 gf::ParamValueList& resp) override {
        electric::DeviceDriver* dev = nullptr;
        hal::IoChannelInfo ch;
        if (!resolveIoPoint(ctx, p, resp, /*wantInput=*/true, dev, ch)) return;

        bool expect = false;
        int timeoutMs = 3000;
        int pollMs = 10;
        p.tryGetBool("Level", expect);
        p.tryGetInt("TimeoutMs", timeoutMs);
        p.tryGetInt("PollIntervalMs", pollMs);
        if (pollMs <= 0) pollMs = 10;

        // 轮询直到电平匹配或超时。真机上 osSleepMs 让出 CPU（osDelay），
        // 主机 POSIX 实现为 std::this_thread::sleep_for。
        int waited = 0;
        bool last = false;
        for (;;) {
            if (dev->iface()->readDigital(ch.channel, true, last) == 0 && last == expect) {
                // 对应 WaitIOInput_Response.IsMatched / LastLevel
                resp.setOK();
                resp.set("IsMatched", "true");
                resp.set("LastLevel", last ? "true" : "false");
                return;
            }
            if (waited >= timeoutMs) {
                // 超时不算驱动错误：Result 成功，用 IsMatched=false 表达未等到
                resp.setOK();
                resp.set("IsMatched", "false");
                resp.set("LastLevel", last ? "true" : "false");
                return;
            }
            os::sleepMs(pollMs);
            waited += pollMs;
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
