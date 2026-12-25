// ============================================================================
// 扩展示例：新增一台设备 + 新增一条设备专用业务指令（不改框架源码）
//
// 对应需求："我现在有了一个新设备，通过设备控制指令扩展，代码如何扩展？"
//
// 新设备"气缸模组"作为例子，扩展分两步：
//   (1) 设备接入：写一个 hal::IDeviceInterface 实现（新设备的"设备接口"），
//       向模块注册一次该型号的接口实现；随后下发系统配置指令 RegisterDevice，
//       模块电气管理对象便按配置创建这台设备 —— 设备接入，不改命令层。
//   (2) 指令扩展：若该设备还需要自己的专用业务指令（如"气缸伸出并等到位"），
//       写一个 core::IDevControlCmd 实现，把它注册进指令插件管理器即可 ——
//       无需改动框架任何文件，直接在运行期注册。
//
// 本示例全部走模块对外唯一入口 dispatch()，即完整链路：
//   指令ID + JSON 参数 -> 插件管理 -> 指令对象 -> 执行上下文 ->
//   设备驱动对象 -> 设备接口实现 -> 共同落点（通道读写）。
// ============================================================================

#include <cstdio>
#include <memory>
#include <string>
#include <vector>

#include "DeviceControlModule/app/dev_control_module_mng.h"
#include "DeviceControlModule/core/dev_control_cmd_executor.h"
#include "DeviceControlModule/core/dev_control_cmd_ids.h"
#include "DeviceControlModule/core/idev_control_cmd.h"
#include "DeviceControlModule/electric/dev_control_callback.h"
#include "CommonModule/json/mini_json.h"
#include "MotionCardModule/interface/hardware_interface.h"
#include "MotionCardModule/interface/hardware_platform.h"
#include "CommonModule/os/os_time.h"
#include "MotionCardModule/platform/sim/host_platform_build.h"

using namespace RTOSDevControlModule;

namespace {

int g_pass = 0;
bool g_failed = false;

void expect(bool cond, const char* msg) {
    if (cond) { ++g_pass; std::printf("[PASS] %s\n", msg); }
    else { g_failed = true; std::printf("[FAIL] %s\n", msg); }
}

// ---------------------------------------------------------------------------
// 第 1 步（设备接入）：新设备的"设备接口"实现 —— hal::IDeviceInterface
//   气缸模组对外暴露 4 个点位：两个电磁阀输出 + 两个到位传感器输入。
//   真机上这里换成写 EtherCAT PDO / 板载 IO，上层命令层完全不用改。
// ---------------------------------------------------------------------------
class CylinderDevice : public hal::IDeviceInterface {
public:
    explicit CylinderDevice(std::string guid) : guid_(std::move(guid)) {
        channels_ = {
            hal::IoChannelInfo{"CYL-EXT", 0, false, false},         // 伸出电磁阀（输出）
            hal::IoChannelInfo{"CYL-RET", 1, false, false},         // 缩回电磁阀（输出）
            hal::IoChannelInfo{"CYL-EXT-SENSOR", 0, true, false},   // 伸出到位（输入）
            hal::IoChannelInfo{"CYL-RET-SENSOR", 1, true, false},   // 缩回到位（输入）
        };
    }

    std::string deviceGuid() const override { return guid_; }
    std::vector<hal::IoChannelInfo> ioChannels() const override { return channels_; }

    int readDigital(int channel, bool isInput, bool& value) override {
        if (!isInput) return -31;
        if (channel == 0) { value = extSensor_; return 0; }  // 伸出到位传感器
        if (channel == 1) { value = retSensor_; return 0; }  // 缩回到位传感器
        return -31;
    }
    int writeDigital(int channel, bool on) override {
        if (channel == 0) { if (on) { extSensor_ = true;  retSensor_ = false; } return 0; }
        if (channel == 1) { if (on) { retSensor_ = true;  extSensor_ = false; } return 0; }
        return -31;
    }
    int readAnalog(int, bool, double&) override { return -32; }
    int writeAnalog(int, double) override { return -32; }
    int setChannelEnabled(int, bool, bool) override { return 0; }

private:
    std::string guid_;
    std::vector<hal::IoChannelInfo> channels_;
    bool extSensor_ = false;
    bool retSensor_ = true;  // 初始缩回到位
};

// ---------------------------------------------------------------------------
// 第 2 步（指令扩展）：新设备的专用业务指令 —— core::IDevControlCmd
//   指令参数：CylinderGuid / Action(Extend|Retract) / TimeoutMs
//   执行路径：逻辑设备 GUID -> 设备驱动对象 -> 设备接口 -> 共同落点（通道读写）
// ---------------------------------------------------------------------------
class CylinderActionCmd : public core::IDevControlCmd {
public:
    std::string cmdId() const override { return "CylinderAction"; }

    void execute(core::DevControlContext& ctx, const gf::ParamValueList& p,
                 gf::ParamValueList& resp) override {
        std::string guid, action;
        if (!p.tryGetString("CylinderGuid", guid) || guid.empty()) {
            resp.setError("缺少参数CylinderGuid"); return;
        }
        if (!p.tryGetString("Action", action) || action.empty()) {
            resp.setError("缺少参数Action"); return;
        }

        // 逻辑设备 GUID -> 设备驱动对象（与运动指令的逻辑轴解析同构）
        electric::DeviceDriver* dev = ctx.electrical()->tryGetDevice(guid);
        if (!dev) { resp.setError("设备不存在: " + guid); return; }

        bool extend = (action == "Extend");
        const std::string coilGuid   = extend ? "CYL-EXT" : "CYL-RET";
        const std::string sensorGuid = extend ? "CYL-EXT-SENSOR" : "CYL-RET-SENSOR";

        hal::IoChannelInfo coil, sensor;
        if (!dev->resolveIo(coilGuid, coil) || !dev->resolveIo(sensorGuid, sensor)) {
            resp.setError("设备通道未定义: " + coilGuid); return;
        }
        int timeoutMs = 500;
        p.tryGetInt("TimeoutMs", timeoutMs);

        // 共同落点：设备接口（写电磁阀）
        if (dev->iface()->writeDigital(coil.channel, true) != 0) {
            resp.setError("电磁阀输出失败: " + coilGuid); return;
        }
        // 等待到位（真机 osDelay 让出 CPU，主机 sleep）
        bool at = false;
        for (int waited = 0;;) {
            if (dev->iface()->readDigital(sensor.channel, true, at) == 0 && at) break;
            if (waited >= timeoutMs) { resp.setError("等待到位超时: " + sensorGuid); return; }
            os::sleepMs(5);
            waited += 5;
        }
        resp.setOK();
        resp.set("Action", action);
        resp.set("SensorGuid", sensorGuid);
    }
};

// ---------------------------------------------------------------------------
// 可选：新设备也可实现回调接口，接入命令事件流（ConfigChanged 等）
// ---------------------------------------------------------------------------
class DeviceEventRecorder : public electric::IDevControlCallback {
public:
    int hits = 0;
    std::string lastTopic;
    void onEvent(const std::string& topic, const std::string&) override {
        ++hits; lastTopic = topic;
    }
};

gf::Json parseObj(const std::string& s) {
    gf::Json j;
    gf::Json::parse(s, j);
    return j;
}

}  // namespace

int main() {
    // ---- 1) 装配模块（接线表里还没有气缸设备，稍后用电气管理器增量接入）----
    core::DevControlModuleCfg cfg;
    cfg.moduleName = "DevControlModule";

    electric::ModuleElectricalCfg ec;
    electric::MotionCardCfg card;
    card.cardGuid = "CARD-G5-0001";
    card.cardName = "虚拟脉冲步进轴卡";
    card.cardType = "STEP_PULSE";
    card.axes.push_back(electric::AxisInfo{"AXIS-Z-0001", "Z", 0});
    card.axes.push_back(electric::AxisInfo{"AXIS-Y-0001", "Y", 1});
    ec.cards.push_back(card);

    auto platform = host::makeVirtualHardwarePlatform();
    auto module = std::make_unique<app::DevControlModuleMng>(cfg, platform, ec);

    // ---- 2) 新设备型号的接口实现只注册一次（工厂"接口注册表"）----
    module->registerDeviceInterface("CYLINDER",
        [](const electric::DeviceCfg& c) -> hal::IDeviceInterface* {
            return new CylinderDevice(c.deviceGuid);
        });
    std::string err;
    expect(module->init(err), "模块装配（含一张运控卡）");

    // ---- 3) 新设备专用业务指令注册进插件管理器（不改框架任何文件）----
    const std::size_t before = module->executor()->plugins().count();
    module->executor()->plugins().registerCmd("CylinderAction",
        []() -> std::unique_ptr<core::IDevControlCmd> {
            return std::make_unique<CylinderActionCmd>();
        });
    expect(module->executor()->plugins().count() == before + 1,
           "新指令已注册（插件数+1）");

    // ---- 4) 挂接新设备的事件回调（任意设备可注册，可扩展新接口）----
    DeviceEventRecorder recorder;
    module->attachCallback(&recorder);

    std::printf("初始拓扑：卡 %zu，设备 %zu，视觉 %zu\n",
                module->electrical()->cardCount(),
                module->electrical()->deviceCount(),
                module->electrical()->visionCount());

    // ---- 5) 运行期增量装配：直接经电气管理器接入气缸（C++ API）。
    //         运行期硬件配置指令默认已被项目配置裁掉，装配走管理器入口 ----
    electric::DeviceCfg cylinder;
    cylinder.deviceGuid = "DEV-CYL-0001";
    cylinder.deviceName = "气缸模组";
    cylinder.deviceType = "CYLINDER";
    std::string cylErr;
    expect(module->electrical()->addDevice(cylinder, cylErr), "增量接入气缸成功");
    expect(module->electrical()->deviceCount() == 1, "电气拓扑已含该设备");
    auto resp = parseObj("{}");

    // ---- 6) 执行新设备的专用业务指令：伸出并等到位 ----
    resp = parseObj(module->dispatch("CylinderAction",
        parseObj("{\"CylinderGuid\":\"DEV-CYL-0001\",\"Action\":\"Extend\","
                 "\"TimeoutMs\":500}")));
    expect(resp.getString("Result") == "0", "CylinderAction 伸出到位");
    expect(resp.getString("Action") == "Extend", "响应回填 Action");

    // ---- 7) 现有通用 IO 指令可直接操作新设备的点位（零改动复用）----
    module->dispatch("SetIOOutput",
        parseObj("{\"IOGuid\":\"CYL-RET\",\"Level\":true}"));
    resp = parseObj(module->dispatch("GetIOInput",
        parseObj("{\"IOGuid\":\"CYL-RET-SENSOR\"}")));
    expect(resp.getString("Level") == "true", "通用 GetIOInput 读到新设备输入点位");

    // ---- 8) 回调对象已把 ConfigChanged 广播给新设备 ----
    expect(recorder.hits >= 1 &&
           recorder.lastTopic == electric::DevControlEventTopic::ConfigChanged,
           "新设备收到配置变更回调");

    // ---- 9) 未注册型号仍会被明确拒绝（可扩展但不失约束）----
    electric::DeviceCfg unknown;
    unknown.deviceGuid = "DEV-XX";
    unknown.deviceName = "未知";
    unknown.deviceType = "NO_SUCH_TYPE";
    std::string unknownErr;
    expect(!module->electrical()->addDevice(unknown, unknownErr), "未注册型号被拒绝");

    std::printf("\n扩展示例完成：%d 项通过%s。\n", g_pass,
                g_failed ? "，存在失败" : "，全部通过");
    return g_failed ? 1 : 0;
}
