#pragma once

// ============================================================================
// 硬件接口层（对应架构图最右侧三个绿色圆形"接口"）
//   IMotionCardInterface  —— 运控卡接口
//   IDeviceInterface      —— 设备接口（数字/模拟 IO、压力等过程量）
//   IVisionInterface      —— 视觉分析接口（本板未接相机，提供占位实现）
//
// 设计原则：
//   * 只表达"能做什么"，不绑定 STM32 / PC / 具体芯片；
//   * 所有方法返回 int：0 = 成功，非 0 = 错误码（与 C# 运控卡返回码语义一致）；
//   * 真机上由 STM32 实现类落到 motor_h743 / app_io / adc_pressure / EtherCAT PDO；
//     PC 仿真由 VirtualMotionCard 等实现，便于无硬件验证整条命令链路。
// ============================================================================

#include <cstdint>
#include <string>
#include <vector>

namespace RTOSDevControlModule {
namespace hal {

// 轴运动状态位（对应 C# GetAxisState 约定的五态，按位返回）
enum AxisStateBit : uint8_t {
    AXIS_POS_LIMIT = 0x01,  // 正限位
    AXIS_HOME      = 0x02,  // 原点信号
    AXIS_NEG_LIMIT = 0x04,  // 负限位
    AXIS_ALARM     = 0x08,  // 报警
    AXIS_ENABLED   = 0x10,  // 使能
};

// 停轴方式（对应 StopType 参数）
enum StopType : uint8_t {
    STOP_DECEL = 0,  // 减速停
    STOP_EMG   = 1,  // 急停
};

// 运动类型（对应 MotionType 参数：0 相对 / 1 绝对）
enum MotionType : uint8_t {
    MOVE_RELATIVE = 0,
    MOVE_ABSOLUTE = 1,
};

/// 运控卡接口：一张卡可含多轴。单位：位置 user unit，速度 user unit/s。
class IMotionCardInterface {
public:
    virtual ~IMotionCardInterface() = default;

    virtual std::string cardGuid() const = 0;
    virtual int axisCount() const = 0;

    // 上电 / 下电
    virtual int servoOn(int axis, bool on) = 0;
    virtual int isServoOn(int axis, bool& on) = 0;

    // 运动
    virtual int absoluteMove(int axis, double pos,
                             double startSpeed, double maxSpeed,
                             double accT, double decT,
                             double accS, double decS) = 0;
    virtual int relativeMove(int axis, double dist,
                             double startSpeed, double maxSpeed,
                             double accT, double decT,
                             double accS, double decS) = 0;
    virtual int jogMove(int axis, bool positive, double maxSpeed) = 0;
    virtual int stopAxis(int axis, StopType how) = 0;
    virtual int waitAxisStop(int axis, int timeoutMs) = 0;
    virtual int isAxisStopped(int axis, bool& stopped) = 0;
    virtual int clearAlarm(int axis) = 0;
    virtual int home(int axis) = 0;

    // 位置
    virtual int getPosition(int axis, double& pos) = 0;
    virtual int setPosition(int axis, double pos) = 0;

    /// 读取五态位（见 AxisStateBit）
    virtual int getStateBits(int axis, uint8_t& bits) = 0;
};

/// 单个 IO 通道描述（对应 C# IOConfig：Guid / 通道号 / 输入输出 / 模拟数字）
struct IoChannelInfo {
    std::string guid;
    int channel = 0;
    bool isInput = true;     // true=输入, false=输出
    bool isAnalog = false;   // true=模拟量, false=数字量
};

/// 设备接口：承载 IO 与过程量（压力等）。一张设备可含多路通道。
class IDeviceInterface {
public:
    virtual ~IDeviceInterface() = default;

    virtual std::string deviceGuid() const = 0;

    // 通道枚举（对应 GetIOConfigList / GetInOutputNum）
    virtual std::vector<IoChannelInfo> ioChannels() const = 0;

    // 数字量
    virtual int readDigital(int channel, bool isInput, bool& value) = 0;
    virtual int writeDigital(int channel, bool on) = 0;

    // 模拟量（AnalogValue 为工程值）
    virtual int readAnalog(int channel, bool isInput, double& value) = 0;
    virtual int writeAnalog(int channel, double value) = 0;

    // 通道使能（对应 SetInOutputNum 的启用/禁用，仿真侧记录状态即可）
    virtual int setChannelEnabled(int channel, bool isInput, bool enabled) = 0;
};

/// 视觉分析接口：本硬件平台未接相机，定义接口与返回结构以对齐架构图。
struct VisionResult {
    bool ok = false;
    std::string model;       // 视觉模板/产品名
    double offsetX = 0.0;    // 补偿 X
    double offsetY = 0.0;    // 补偿 Y
    double angle = 0.0;      // 角度补偿
    std::string message;
};

class IVisionInterface {
public:
    virtual ~IVisionInterface() = default;
    virtual std::string visionGuid() const = 0;
    /// 触发一次视觉分析。真机接到相机 SDK 时实现；默认实现返回未就绪。
    virtual int analyze(const std::string& model, VisionResult& out) = 0;
};

}  // namespace hal
}  // namespace RTOSDevControlModule
