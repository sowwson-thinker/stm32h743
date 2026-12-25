// ============================================================================
// STM32H743 真机硬件接口实现 + 平台装配
//   Stm32AxisControl   : hal::IAxisControl       -> motor_h743（脉冲型步进，单轴）
//   Stm32AnalogStateIO : hal::IAnalogStateIOBase -> app_io（1 路 DO / 1 路 DI）
//                                                  + adc_pressure（压力模拟量输入）
//   Stm32VisionDriver  : hal::IVisionDriver      -> 本板无相机，返回未就绪（占位）
//
// 三个实现类的类名 / 接口名 / 成员名与 hal 层（Griffins 命名）保持一致；
// 动作类成员统一收敛到 execCmd(cmdId, param) 命令总线式下发，
// 与主机仿真实现 VirtualAxisControl 同构 —— 业务层看到的两条实现路径完全一致。
//
// 对外暴露 RtosDevPlatform_GetModule()，供 LwIP 桥接获取已初始化模块。
// ============================================================================
#include <cstdint>
#include <cstring>
#include <map>
#include <memory>
#include <string>
#include <utility>
#include <vector>

#include "CommonModule/os/os_diag.h"
#include "DeviceControlModule/app/dev_control_module_mng.h"
#include "DeviceControlModule/config/project_assembly.h"
#include "DeviceControlModule/electric/module_electrical_manager.h"
#include "DeviceControlModule/factory/driver_factories.h"
#include "AxisCardModule/bus/bus_factory.h"
#include "AxisCardModule/cia402/cia402_pdo_model.h"
#include "AxisCardModule/interface/axis_card_cmd.h"
#include "AxisCardModule/interface/hardware_interface.h"
#include "AxisCardModule/interface/hardware_platform.h"

extern "C" {
#include "motor_h743.h"
#include "app_io.h"
#include "adc_pressure.h"
}

// 板载默认电气配置 GUID（与上位机/电气配置工具约定，可按实际修改）
#define GKG_CARD_GUID    "CARD-GKG-0001"
#define GKG_AXIS_GUID    "AXIS-Z-0001"
#define GKG_DEVICE_GUID  "DEV-GKG-0001"
#define GKG_IO_OUT_LED   "IO-OUT-LED0"
#define GKG_IO_IN_KEY    "IO-IN-KEY0"
#define GKG_IO_PRESSURE  "IO-AIN-PRESSURE"

namespace {

using namespace RTOSDevControlModule;

// ---------------------------------------------------------------------------
// 运控卡接口实现：单板单轴脉冲步进
//   对应 IMotionControl 的 IniMotionCard / CloseMotionCard / SetAxisCfgInfo /
//   GetCardSoftVersion / ExecCmd / SupportAxisNum。
//   注意：不调用 motor_init()——它是早前为快速跑通 CiA402/EtherCAT 从站端口移植
//   而加的 shim（只把 MOTOR_ENA_PIN / MOTOR_DIR_PIN 拉到低电平），本项目不需要。
//   脉冲输出本身仍由 motor_enable / motor_dir / motor_set_pulse_freq / motor_stop 承担。
// ---------------------------------------------------------------------------
class Stm32AxisControl : public hal::IAxisControl {
public:
    explicit Stm32AxisControl(std::string guid) : guid_(std::move(guid)) {}

    std::string cardGuid() const override { return guid_; }
    int supportAxisNum() const override { return 1; }

    // ---- 对应 IMotionControl 的卡级成员 ----
    int iniAxisCard(int, const std::string&) override { return 0; }
    int closeAxisCard(int) override { return 0; }
    int setAxisCfgInfo(int, const std::string&) override { return 0; }
    int getCardSoftVersion(int& version) override { version = 1; return 0; }

    /// 绑定"轴 GUID -> 物理轴号"（对应 G5 由 IniMotionCard 配置建立轴表）。
    void bindAxisGuid(int axis, const std::string& guid) override {
        if (!guid.empty()) axisByGuid_[guid] = axis;
    }

    // ---- 对应 IMotionControl.ExecCmd：所有动作经命令总线下发 ----
    //
    // 当前 C 驱动只提供"频率+方向"的脉冲输出，绝对/相对定位在此封装为：
    // 设置方向与脉冲频率，并按 (距离/频率) 估算运动时间，用软定时标记到位。
    // 若后续接入 EtherCAT CiA402 步进（对象字典目标位置/控制字），
    // 在本类内替换为 PDO 写入即可，上层命令不变。
    std::unique_ptr<hal::AxisControl_Cmd_Response_Base>
    execCmd(const std::string& cmdId, const hal::AxisControl_Cmd_Param_Base& param) override {
        if (param.bindFailed()) return fail(param.bindError);

        if (cmdId == hal::AxisControlCategoryBaseCmdIds::AbsoluteMove) {
            const auto& p = static_cast<const hal::AbsoluteMoveCommandParam&>(param);
            int a = axisOf(p.guid);
            if (!okAxis(a)) return fail("axis not found");
            pendingPos_ = p.pos;
            return ret(startPulse(p.pos - curPos_, p.maxSpeed));
        }
        if (cmdId == hal::AxisControlCategoryBaseCmdIds::RelativeMove) {
            const auto& p = static_cast<const hal::RelativeMoveCommandParam&>(param);
            int a = axisOf(p.guid);
            if (!okAxis(a)) return fail("axis not found");
            pendingPos_ = curPos_ + p.pos;
            return ret(startPulse(p.pos, p.maxSpeed));
        }
        if (cmdId == hal::AxisControlCategoryBaseCmdIds::VelocityMove) {
            const auto& p = static_cast<const hal::VelocityMoveCommandParam&>(param);
            int a = axisOf(p.guid);
            if (!okAxis(a)) return fail("axis not found");
            // 点动式速度运动：方向由速度符号决定
            motor_dir(p.maxSpeed >= 0.0 ? 0 : 1);
            motor_set_pulse_freq(speedToFreq(p.maxSpeed));
            moving_ = true;
            return ret(0);
        }
        if (cmdId == hal::AxisControlCategoryBaseCmdIds::AxisStop) {
            const auto& p = static_cast<const hal::AxisStopCommandParam&>(param);
            int a = axisOf(p.guid);
            if (!okAxis(a)) return fail("axis not found");
            // stopType：0=减速停 1=急停；当前脉冲驱动只有一种停机方式
            (void)p.stopType;
            motor_stop();
            moving_ = false;
            return ret(0);
        }
        if (cmdId == hal::AxisControlCategoryBaseCmdIds::WaitAxisStop) {
            const auto& p = static_cast<const hal::WaitAxisStopCommandParam&>(param);
            int a = axisOf(p.guid);
            if (!okAxis(a)) return fail("axis not found");
            return ret(waitStop(p.timeOut));
        }
        if (cmdId == hal::AxisControlCategoryBaseCmdIds::AxisHome) {
            const auto& p = static_cast<const hal::AxisHomeCommandParam&>(param);
            int a = axisOf(p.guid);
            if (!okAxis(a)) return fail("axis not found");
            // 当前无原点传感器映射到运控卡；回零交由设备 IO + 工艺实现，
            // 这里清位置并回成功以保持链路可用。
            curPos_ = 0.0;
            return ret(0);
        }
        if (cmdId == hal::AxisControlCategoryBaseCmdIds::AxisEnabled) {
            const auto& p = static_cast<const hal::AxisEnabledCommandParam&>(param);
            int a = axisOf(p.guid);
            if (!okAxis(a)) return fail("axis not found");
            motor_enable(p.enabled ? 1 : 0);
            enabled_ = p.enabled;
            return ret(0);
        }
        if (cmdId == hal::AxisControlCategoryBaseCmdIds::ClearAxisAlarm) {
            const auto& p = static_cast<const hal::ClearAxisAlarmCommandParam&>(param);
            int a = axisOf(p.guid);
            if (!okAxis(a)) return fail("axis not found");
            alarm_ = false;
            return ret(0);
        }
        if (cmdId == hal::AxisControlCategoryBaseCmdIds::GetAxisPos) {
            const auto& p = static_cast<const hal::GetAxisPosByGuidCommandParam&>(param);
            int a = axisOf(p.guid);
            if (!okAxis(a)) return fail("axis not found");
            pollMove();
            auto r = std::unique_ptr<hal::AxisControl_Cmd_Response_Base>(
                new hal::GetAxisPosCommandResponse());
            r->result = 0;
            static_cast<hal::GetAxisPosCommandResponse*>(r.get())->axisPos = curPos_;
            return r;
        }
        if (cmdId == hal::AxisControlCategoryBaseCmdIds::SetAxisPos) {
            const auto& p = static_cast<const hal::SetAxisPosCommandParam&>(param);
            if (!okAxis(p.axis)) return fail("axis not found");
            curPos_ = p.axisPos;
            return ret(0);
        }
        if (cmdId == hal::AxisControlCategoryBaseCmdIds::GetAxisState) {
            const auto& p = static_cast<const hal::GetAxisStateByGuidCommandParam&>(param);
            int a = axisOf(p.guid);
            if (!okAxis(a)) return fail("axis not found");
            auto r = std::unique_ptr<hal::AxisControl_Cmd_Response_Base>(
                new hal::GetAxisStateCommandResponse());
            r->result = 0;
            uint8_t bits = 0;
            // 正负限位/原点当前未接到运控卡专用输入，默认 0；
            // 报警/使能由内部状态给出。
            if (alarm_) bits |= hal::AXIS_ALARM;
            if (enabled_) bits |= hal::AXIS_ENABLED;
            static_cast<hal::GetAxisStateCommandResponse*>(r.get())->state = bits;
            return r;
        }
        if (cmdId == hal::AxisControlCategoryBaseCmdIds::GetCardSoftVersion) {
            auto r = std::unique_ptr<hal::AxisControl_Cmd_Response_Base>(
                new hal::GetCardSoftVersionCommandResponse());
            r->result = 0;
            static_cast<hal::GetCardSoftVersionCommandResponse*>(r.get())->version = 1;
            return r;
        }
        return fail("unsupported cmd: " + cmdId);
    }

private:
    static void osDelayMs(uint32_t ms);

    bool okAxis(int a) const { return a == 0; }

    /// 轴 GUID -> 物理轴号；未登记的纯数字串按轴号理解，其余返回 -1。
    int axisOf(const std::string& guid) const {
        if (guid.empty()) return -1;
        auto it = axisByGuid_.find(guid);
        if (it != axisByGuid_.end()) return it->second;
        bool digits = true;
        for (char c : guid) {
            if (c < '0' || c > '9') { digits = false; break; }
        }
        return digits ? std::atoi(guid.c_str()) : -1;
    }

    uint32_t speedToFreq(double speed) const {
        // 速度 user unit/s -> 脉冲频率。这里 1:1 并夹到 100kHz 内，
        // 实际应按丝距/细分数换算（在电气配置中给出脉冲当量）。
        if (speed < 0) speed = -speed;
        uint32_t f = static_cast<uint32_t>(speed);
        if (f == 0) f = 1000;
        if (f > 100000) f = 100000;
        return f;
    }

    int startPulse(double dist, double maxSpeed) {
        if (dist == 0.0) { motor_stop(); moving_ = false; return 0; }
        motor_dir(dist > 0 ? 0 : 1);
        pulseFreq_ = speedToFreq(maxSpeed);
        motor_set_pulse_freq(pulseFreq_);
        moving_ = true;
        moveStartTick_ = HAL_GetTick();
        // 估算运动时长：脉冲数 = |dist|(按 1:1 脉冲当量) / 频率。
        // 真机应依据电气配置的脉冲当量(脉冲/user unit)换算。
        double pulses = dist > 0 ? dist : -dist;
        moveDurationMs_ = static_cast<uint32_t>(pulses / pulseFreq_ * 1000.0);
        return 0;
    }

    // 在查询类操作前推进运动状态：到时则停脉冲并提交目标位置。
    void pollMove() {
        if (!moving_) return;
        if ((HAL_GetTick() - moveStartTick_) >= moveDurationMs_) {
            motor_stop();
            moving_ = false;
            curPos_ = pendingPos_;
        }
    }

    int waitStop(int timeoutMs) {
        if (timeoutMs <= 0) timeoutMs = 60000;
        uint32_t start = HAL_GetTick();
        while (moving_) {
            pollMove();
            if (!moving_) break;
            if (static_cast<int>(HAL_GetTick() - start) > timeoutMs) {
                return -22;  // 超时
            }
            osDelayMs(5);
        }
        return 0;
    }

    static std::unique_ptr<hal::AxisControl_Cmd_Response_Base> ret(int code) {
        auto r = std::unique_ptr<hal::AxisControl_Cmd_Response_Base>(
            new hal::AxisControl_Cmd_Response_Base());
        r->result = code;
        return r;
    }
    static std::unique_ptr<hal::AxisControl_Cmd_Response_Base> fail(const std::string& msg) {
        auto r = std::unique_ptr<hal::AxisControl_Cmd_Response_Base>(
            new hal::AxisControl_Cmd_Response_Base());
        r->result = -21;
        r->errorMsg = msg;
        return r;
    }

    std::string guid_;
    double curPos_ = 0.0;
    double pendingPos_ = 0.0;
    bool enabled_ = false;
    bool moving_ = false;
    bool alarm_ = false;
    uint32_t pulseFreq_ = 0;
    uint32_t moveStartTick_ = 0;
    uint32_t moveDurationMs_ = 0;
    std::map<std::string, int> axisByGuid_;
};

// 真机直接返回（osDelay 由 CMSIS-RTOS2 提供，包含 main.h 链路已具备）
void Stm32AxisControl::osDelayMs(uint32_t ms) {
    // HAL_Delay 由 stm32h7xx_hal.h（经文件顶部 motor_h743.h 链路）声明；
    // 不在函数体内再写 extern 声明，否则 armclang 会报
    // "-Wundefined-internal: has internal linkage but is not defined"。
    HAL_Delay(ms);
}

// ---------------------------------------------------------------------------
// 设备接口实现：1 路数字输出 + 1 路数字输入 + 1 路模拟量(压力)
//   对应 IAnalogStateIOBase 的 StateChannelInfos / AnalogChannelInfos /
//   GetStateChannelInfo / GetAnalogChannelInfo / ReadState / WriteState /
//   ReadAnlog / WriteAnlog（并含 IGenericDevicePlugin 的 Name / Init）。
// ---------------------------------------------------------------------------
class Stm32AnalogStateIO : public hal::IAnalogStateIOBase {
public:
    explicit Stm32AnalogStateIO(std::string guid) : guid_(std::move(guid)) {
        APP_IO_Init();
        outState_ = false;
        channels_ = {
            hal::IoChannelInfo{GKG_IO_OUT_LED,  0, /*in*/false, /*analog*/false},
            hal::IoChannelInfo{GKG_IO_IN_KEY,   0, /*in*/true,  /*analog*/false},
            hal::IoChannelInfo{GKG_IO_PRESSURE, 0, /*in*/true,  /*analog*/true},
        };
        din_.assign(1, false);
    }

    std::string name() const override { return "GKG_IO"; }
    std::string deviceGuid() const override { return guid_; }
    int init(const std::string&) override { return 0; }

    std::vector<hal::IoChannelInfo> stateChannelInfos() const override {
        std::vector<hal::IoChannelInfo> v;
        for (const auto& c : channels_) {
            if (!c.isAnalog) v.push_back(c);
        }
        return v;
    }
    std::vector<hal::IoChannelInfo> analogChannelInfos() const override {
        std::vector<hal::IoChannelInfo> v;
        for (const auto& c : channels_) {
            if (c.isAnalog) v.push_back(c);
        }
        return v;
    }
    int getStateChannelInfo(const std::string& guid, hal::IoChannelInfo& out) const override {
        for (const auto& c : channels_) {
            if (!c.isAnalog && c.guid == guid) { out = c; return 0; }
        }
        return -31;
    }
    int getAnalogChannelInfo(const std::string& guid, hal::IoChannelInfo& out) const override {
        for (const auto& c : channels_) {
            if (c.isAnalog && c.guid == guid) { out = c; return 0; }
        }
        return -32;
    }

    // 对应 ReadState / WriteState（数字量，按通道 GUID 寻址）
    int readState(const std::string& guid, bool& value) override {
        hal::IoChannelInfo c;
        if (getStateChannelInfo(guid, c) != 0) return -31;
        if (c.isInput) {
            value = APP_IO_ReadDigitalInputs() != 0;
        } else {
            value = outState_;
        }
        return 0;
    }
    int writeState(const std::string& guid, bool on) override {
        hal::IoChannelInfo c;
        if (getStateChannelInfo(guid, c) != 0) return -31;
        if (c.isInput) return -31;  // 输入点不可写
        outState_ = on;
        APP_IO_WriteDigitalOutputs(on ? 0x01 : 0x00);
        return 0;
    }
    // 对应 ReadAnlog / WriteAnlog（模拟量）
    int readAnlog(const std::string& guid, double& value) override {
        hal::IoChannelInfo c;
        if (getAnalogChannelInfo(guid, c) != 0) return -32;
        // g_pressure.i32Pressure_mN 单位 mN，转成 N 作为工程值
        value = static_cast<double>(g_pressure.i32Pressure_mN) / 1000.0;
        return 0;
    }
    int writeAnlog(const std::string&, double) override {
        return -33;  // 本设备无模拟量输出
    }

private:
    std::string guid_;
    std::vector<hal::IoChannelInfo> channels_;
    std::vector<bool> din_;
    bool outState_ = false;
};

// ---------------------------------------------------------------------------
// 视觉接口占位：本板未接相机
// ---------------------------------------------------------------------------
class Stm32VisionDriver : public hal::IVisionDriver {
public:
    explicit Stm32VisionDriver(std::string guid) : guid_(std::move(guid)) {}

    std::string visionGuid() const override { return guid_; }
    int init(const std::string&) override { return 0; }

    std::unique_ptr<hal::Vision_Cmd_Response_Base>
    execCmd(const std::string&, const hal::Vision_Cmd_Param_Base&) override {
        auto r = std::unique_ptr<hal::Vision_Cmd_Response_Base>(new hal::Vision_Cmd_Response_Base());
        r->result = -41;
        r->ok = false;
        r->message = "本板未接视觉设备";
        return r;
    }

private:
    std::string guid_;
};

// ---------------------------------------------------------------------------
// CiA402 运控卡（EtherCAT / FMC 并口）—— 装配期总线适配
//   本卡走哪条通信方式、从站号、窗口参数与脉冲当量，全部来自项目配置的接线表
//   （DeviceControlModule/config/project_wiring.hpp）；设备控制指令只落到统一接口，不携带总线。
//   实现见文件末尾 makePlatformBusTransport（RTOSDevControlModule::project 命名空间）。

// ---------------------------------------------------------------------------
// 模块单例装配
// ---------------------------------------------------------------------------
std::unique_ptr<app::DevControlModuleMng> g_module;

app::DevControlModuleMng* buildModule() {
    RTOSDEV_DIAG("[INIT] ---- stm32 platform build begin ----\n");
    auto platform = std::make_shared<hal::HardwarePlatform>();

    platform->registerAxisType("STEP_PULSE",
        [](const std::string&, const std::string& guid) -> hal::IAxisControl* {
            return new Stm32AxisControl(guid);
        });
    platform->registerDeviceType("GKG_IO",
        [](const std::string&, const std::string& guid) -> hal::IAnalogStateIOBase* {
            return new Stm32AnalogStateIO(guid);
        });
    platform->registerVisionType("NONE",
        [](const std::string&, const std::string& guid) -> hal::IVisionDriver* {
            return new Stm32VisionDriver(guid);
        });
    RTOSDEV_DIAG("[INIT] platform types registered: STEP_PULSE / GKG_IO / NONE\n");

    core::DevControlModuleCfg cfg;
    cfg.listenPort = 9000;
    RTOSDEV_DIAG("[INIT] module cfg: name=%s listenPort=%d\n",
                 cfg.moduleName.c_str(), cfg.listenPort);

    // 电气形态来自项目配置的接线表（装配期决定）：接哪些卡 / 设备 / 视觉、
    // 各自轴表、每张卡走哪条硬件通信方式，编译期按 project_parts.hpp 裁剪。
    electric::ModuleElectricalCfg ec = project::buildWiringCfg();
    RTOSDEV_DIAG("[INIT] wiring parsed: cards=%u devices=%u visions=%u\n",
                 static_cast<unsigned>(ec.cards.size()),
                 static_cast<unsigned>(ec.devices.size()),
                 static_cast<unsigned>(ec.visions.size()));
    for (int i = 0; i < project::kAxisCardCount; ++i) {
        const project::CardWiring& w = project::kAxisCards[i];
        if (w.guid == nullptr) continue;
        RTOSDEV_DIAG("[INIT]   wiring card: guid=%s type=%s bus=%s node=%d axes=%d\n",
                     w.guid, w.type ? w.type : "?", project::busName(w.bus),
                     w.node, w.axisCount);
    }
    for (int i = 0; i < project::kDeviceCount; ++i) {
        const project::DeviceWiring& w = project::kDevices[i];
        if (w.guid == nullptr) continue;
        RTOSDEV_DIAG("[INIT]   wiring device: guid=%s type=%s\n",
                     w.guid, w.type ? w.type : "?");
    }
    for (int i = 0; i < project::kVisionCount; ++i) {
        const project::VisionWiring& w = project::kVisions[i];
        if (w.guid == nullptr) continue;
        RTOSDEV_DIAG("[INIT]   wiring vision: guid=%s type=%s\n",
                     w.guid, w.type ? w.type : "?");
    }

    auto module = std::make_unique<app::DevControlModuleMng>(cfg, platform, ec);
    // 装配期注册：接线表里"走总线的卡型号 -> 接口实现"（须在 init 之前）
    project::registerWiringInterfaces(module.get());
    RTOSDEV_DIAG("[INIT] wiring interfaces registered (bus cards)\n");
    std::string err;
    bool ok = module->init(err);
    RTOSDEV_DIAG("[INIT] module->init ret=%s\n", ok ? "true" : "false");
    if (!ok) {
        // 真机初始化失败：保留模块指针但记录错误，避免网络任务空指针。
        RTOSDEV_DIAG("[INIT] stm32 platform build FAILED: err=%s\n", err.c_str());
    } else {
        RTOSDEV_DIAG("[INIT] ---- stm32 platform build done (OK) ----\n");
    }
    return module.release();
}

}  // namespace

extern "C" app::DevControlModuleMng* RtosDevPlatform_GetModule(void) {
    if (!g_module) g_module.reset(buildModule());
    return g_module.get();
}

namespace RTOSDevControlModule {
namespace project {

// ---- 真机总线端口：平台侧把底层读写函数注入传输对象 ----
// 接线表里的通信方式（EtherCAT / FMC 并行总线）在此被翻译成对应传输对象；
// 上电自检阶段读写先落到 CiA402 过程映像软件模型，便于在真实驱动器接入前
// 验证整条配置链路与指令通道。接真实从站时只改下面两个回调的实现。
namespace {
std::unique_ptr<hal::Cia402PdoModel> g_bus_pdo;  // 空指针常量初始化，无全局构造顺序问题

int busWriteCb(uint32_t addr, int32_t value) {
    return g_bus_pdo ? g_bus_pdo->write(addr, value) : hal::kErrBusNotReady;
}
int busReadCb(uint32_t addr, int32_t& value) {
    return g_bus_pdo ? g_bus_pdo->read(addr, value) : hal::kErrBusNotReady;
}
}  // namespace

std::unique_ptr<hal::IBusTransport> makePlatformBusTransport(const CardWiring& wiring) {
    if (wiring.bus == BusKind::BoardDirect) return nullptr;
    if (!g_bus_pdo) g_bus_pdo.reset(new hal::Cia402PdoModel());
    return hal::makeBusTransport(wiring.bus, wiring.node, wiring.windowBase,
                                 wiring.windowBytes, busWriteCb, busReadCb);
}

}  // namespace project
}  // namespace RTOSDevControlModule
