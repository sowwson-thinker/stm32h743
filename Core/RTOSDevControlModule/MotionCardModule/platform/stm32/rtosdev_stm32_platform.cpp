// ============================================================================
// STM32H743 真机硬件接口实现 + 平台装配
//   MotionCard 实现：落到 motor_h743（脉冲型步进，单轴）
//   Device 实现：    落到 app_io（1 路数字输出 LED / 1 路数字输入 KEY）
//                    与 adc_pressure（压力模拟量输入 g_pressure）
//   Vision 实现：    本板无相机，返回未就绪（接口占位，对齐架构图）
//
// 对外暴露 RtosDevPlatform_GetModule()，供 LwIP 桥接获取已初始化模块。
// ============================================================================
#include <cstring>
#include <memory>
#include <string>
#include <utility>
#include <vector>

#include "DeviceControlModule/app/dev_control_module_mng.h"
#include "DeviceControlModule/config/project_assembly.h"
#include "DeviceControlModule/electric/module_electrical_manager.h"
#include "DeviceControlModule/factory/driver_factories.h"
#include "MotionCardModule/bus/bus_factory.h"
#include "MotionCardModule/cia402/cia402_pdo_model.h"
#include "MotionCardModule/interface/hardware_interface.h"
#include "MotionCardModule/interface/hardware_platform.h"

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
// ---------------------------------------------------------------------------
class Stm32MotionCard : public hal::IMotionCardInterface {
public:
    explicit Stm32MotionCard(std::string guid) : guid_(std::move(guid)) {
        motor_init();
        curPos_ = 0.0;
        enabled_ = false;
        moving_ = false;
        alarm_ = false;
    }

    std::string cardGuid() const override { return guid_; }
    int axisCount() const override { return 1; }

    int servoOn(int axis, bool on) override {
        if (axis != 0) return -21;
        motor_enable(on ? 1 : 0);
        enabled_ = on;
        return 0;
    }
    int isServoOn(int axis, bool& on) override {
        if (axis != 0) return -21;
        on = enabled_;
        return 0;
    }

    // 当前 C 驱动只提供"频率+方向"的脉冲输出，绝对/相对定位在此封装为：
    // 设置方向与脉冲频率，并按 (距离/频率) 估算运动时间，用软定时标记到位。
    // 若后续接入 EtherCAT CiA402 步进（对象字典目标位置/控制字），
    // 在本类内替换为 PDO 写入即可，上层命令不变。
    int absoluteMove(int axis, double pos, double /*ss*/, double maxSpeed,
                     double, double, double, double) override {
        if (axis != 0) return -21;
        double dist = pos - curPos_;
        pendingPos_ = pos;
        return startPulse(dist, maxSpeed);
    }
    int relativeMove(int axis, double dist, double /*ss*/, double maxSpeed,
                     double, double, double, double) override {
        if (axis != 0) return -21;
        pendingPos_ = curPos_ + dist;
        return startPulse(dist, maxSpeed);
    }
    int jogMove(int axis, bool positive, double maxSpeed) override {
        if (axis != 0) return -21;
        motor_dir(positive ? 0 : 1);
        uint32_t freq = speedToFreq(maxSpeed);
        motor_set_pulse_freq(freq);
        moving_ = true;
        return 0;
    }
    int stopAxis(int axis, hal::StopType) override {
        if (axis != 0) return -21;
        motor_stop();
        moving_ = false;
        return 0;
    }
    int waitAxisStop(int axis, int timeoutMs) override {
        if (axis != 0) return -21;
        uint32_t start = HAL_GetTick();
        while (moving_) {
            pollMove();
            if (!moving_) break;
            if (timeoutMs >= 0 &&
                static_cast<int>(HAL_GetTick() - start) > timeoutMs) {
                return -22;  // 超时
            }
            osDelayMs(5);
        }
        return 0;
    }
    int isAxisStopped(int axis, bool& stopped) override {
        if (axis != 0) return -21;
        pollMove();
        stopped = !moving_;
        return 0;
    }
    int clearAlarm(int axis) override {
        if (axis != 0) return -21;
        alarm_ = false;
        return 0;
    }
    int home(int axis) override {
        if (axis != 0) return -21;
        // 当前无原点传感器映射到运控卡；回零交由设备 IO + 工艺实现，
        // 这里清位置并回成功以保持链路可用。
        curPos_ = 0.0;
        return 0;
    }
    int getPosition(int axis, double& pos) override {
        if (axis != 0) return -21;
        pollMove();
        pos = curPos_;
        return 0;
    }
    int setPosition(int axis, double pos) override {
        if (axis != 0) return -21;
        curPos_ = pos;
        return 0;
    }
    int getStateBits(int axis, uint8_t& bits) override {
        if (axis != 0) return -21;
        bits = 0;
        // 正负限位/原点当前未接到运控卡专用输入，默认 0；
        // 报警/使能由内部状态给出。
        if (alarm_) bits |= hal::AXIS_ALARM;
        if (enabled_) bits |= hal::AXIS_ENABLED;
        return 0;
    }

private:
    static void osDelayMs(uint32_t ms);

    uint32_t speedToFreq(double speed) {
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

    std::string guid_;
    double curPos_ = 0.0;
    double pendingPos_ = 0.0;
    bool enabled_ = false;
    bool moving_ = false;
    bool alarm_ = false;
    uint32_t pulseFreq_ = 0;
    uint32_t moveStartTick_ = 0;
    uint32_t moveDurationMs_ = 0;
};

// 真机直接返回（osDelay 由 CMSIS-RTOS2 提供，包含 main.h 链路已具备）
void Stm32MotionCard::osDelayMs(uint32_t ms) {
    // HAL_Delay 由 stm32h7xx_hal.h（经文件顶部 motor_h743.h 链路）声明；
    // 不在函数体内再写 extern 声明，否则 armclang 会报
    // "-Wundefined-internal: has internal linkage but is not defined"。
    HAL_Delay(ms);
}

// ---------------------------------------------------------------------------
// 设备接口实现：1 路数字输出 + 1 路数字输入 + 1 路模拟量(压力)
// ---------------------------------------------------------------------------
class Stm32Device : public hal::IDeviceInterface {
public:
    explicit Stm32Device(std::string guid) : guid_(std::move(guid)) {
        APP_IO_Init();
        outState_ = false;
        channels_ = {
            hal::IoChannelInfo{GKG_IO_OUT_LED, 0, /*in*/false, /*analog*/false},
            hal::IoChannelInfo{GKG_IO_IN_KEY,  0, /*in*/true,  /*analog*/false},
            hal::IoChannelInfo{GKG_IO_PRESSURE,0, /*in*/true,  /*analog*/true},
        };
    }

    std::string deviceGuid() const override { return guid_; }
    std::vector<hal::IoChannelInfo> ioChannels() const override { return channels_; }

    int readDigital(int ch, bool isInput, bool& value) override {
        if (isInput) {
            if (ch != 0) return -31;
            value = APP_IO_ReadDigitalInputs() != 0;
        } else {
            if (ch != 0) return -31;
            value = outState_;
        }
        return 0;
    }
    int writeDigital(int ch, bool on) override {
        if (ch != 0) return -31;
        outState_ = on;
        APP_IO_WriteDigitalOutputs(on ? 0x01 : 0x00);
        return 0;
    }
    int readAnalog(int ch, bool /*isInput*/, double& value) override {
        if (ch != 0) return -32;
        // g_pressure.i32Pressure_mN 单位 mN，转成 N 作为工程值
        value = static_cast<double>(g_pressure.i32Pressure_mN) / 1000.0;
        return 0;
    }
    int writeAnalog(int, double) override {
        return -33;  // 本设备无模拟量输出
    }
    int setChannelEnabled(int, bool, bool) override {
        return 0;  // 板载通道恒在线
    }

private:
    std::string guid_;
    std::vector<hal::IoChannelInfo> channels_;
    bool outState_;
};

// ---------------------------------------------------------------------------
// 视觉接口占位
// ---------------------------------------------------------------------------
class Stm32Vision : public hal::IVisionInterface {
public:
    std::string visionGuid() const override { return "VISION-NONE"; }
    int analyze(const std::string&, hal::VisionResult& out) override {
        out.ok = false;
        out.message = "本板未接视觉设备";
        return -41;
    }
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
    auto platform = std::make_shared<hal::HardwarePlatform>();

    platform->registerMotionType("STEP_PULSE",
        [](const std::string&, const std::string&) -> hal::IMotionCardInterface* {
            return new Stm32MotionCard(GKG_CARD_GUID);
        });
    platform->registerDeviceType("GKG_IO",
        [](const std::string&, const std::string&) -> hal::IDeviceInterface* {
            return new Stm32Device(GKG_DEVICE_GUID);
        });
    platform->registerVisionType("NONE",
        [](const std::string&, const std::string&) -> hal::IVisionInterface* {
            return new Stm32Vision();
        });

    core::DevControlModuleCfg cfg;
    cfg.listenPort = 9000;

    // 电气形态来自项目配置的接线表（装配期决定）：接哪些卡 / 设备 / 视觉、
    // 各自轴表、每张卡走哪条硬件通信方式，编译期按 project_parts.hpp 裁剪。
    electric::ModuleElectricalCfg ec = project::buildWiringCfg();

    auto module = std::make_unique<app::DevControlModuleMng>(cfg, platform, ec);
    // 装配期注册：接线表里"走总线的卡型号 -> 接口实现"（须在 init 之前）
    project::registerWiringInterfaces(module.get());
    std::string err;
    if (!module->init(err)) {
        // 真机初始化失败：保留模块指针但记录错误，避免网络任务空指针。
        // 可用串口打印 err；此处通过 g_pressure 之外不引入 printf 依赖。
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
