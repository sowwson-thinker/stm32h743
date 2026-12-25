#pragma once

// ============================================================================
// 硬件接口层（对应 Griffins.ImeIOT.Generic 的三个硬件接口）
//   IAxisControl        <- Griffins.ImeIOT.Generic.MotionControl.IMotionControl
//   IAnalogStateIOBase  <- Griffins.ImeIOT.Generic.ElectronicControl.IAnalogStateIOBase
//                          （并合并 IGenericDevicePlugin 的 Name / Init）
//   IVisionDriver       <- Griffins.ImeIOT.Generic.Vision.IVisionDriver
//
// 术语映射：G5 全程用 MotionControl，本工程统一用 Axis（仅 Motion->Axis 一处）。
// ---------------------------------------------------------------------------
// 关键结构变化（相对旧版把 15 个动作方法直接挂在接口上）：
//   动作类成员全部收进 execCmd(cmdId, param) 命令总线式下发，
//   与 IMotionControl 的实际形态保持一致；命令 ID 与参数/响应类见
//   axis_card_cmd.h（AxisControlCategoryBaseCmdIds / AxisControlCategoryACmdIds）。
// ---------------------------------------------------------------------------
// 所有 execCmd 返回 int 语义的响应对象：result == 0 表示成功。
// 真机由 STM32 实现类落到 motor_h743 / app_io / adc_pressure / EtherCAT PDO；
// PC 仿真由 VirtualAxisControl 等实现，便于无硬件验证整条命令链路。
// ============================================================================

#include <cstdint>
#include <memory>
#include <string>
#include <vector>

#include "AxisCardModule/interface/axis_card_cmd.h"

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

// 停轴方式（对应 AxisStopCommandParam.stopType）
enum StopType : uint8_t {
    STOP_DECEL = 0,  // 减速停
    STOP_EMG   = 1,  // 急停
};

// 运动类型（对应各运动命令的 motionType：0 相对 / 1 绝对）
enum AxisType : uint8_t {
    MOVE_RELATIVE = 0,
    MOVE_ABSOLUTE = 1,
};

/// IO 通道描述（对应 Griffins 的 StateChannelInfo / AnalogChannelInfo）
struct IoChannelInfo {
    std::string guid;
    int channel = 0;
    bool isInput = true;     // true=输入, false=输出
    bool isAnalog = false;   // true=模拟量, false=数字量
};

/// 运控卡接口，对应 Griffins.ImeIOT.Generic.MotionControl.IMotionControl。
class IAxisControl {
public:
    virtual ~IAxisControl() = default;

    // ---- 与 IMotionControl 逐字对应的 5 个成员 ----
    /// 对应 IMotionControl.IniMotionCard(int, byte[])
    virtual int iniAxisCard(int cardNo, const std::string& cardInfo) = 0;
    /// 对应 IMotionControl.CloseMotionCard(int)
    virtual int closeAxisCard(int cardNo) = 0;
    /// 对应 IMotionControl.SetAxisCfgInfo(int, byte[])
    virtual int setAxisCfgInfo(int cardNo, const std::string& cfg) = 0;
    /// 对应 IMotionControl.GetCardSoftVersion
    virtual int getCardSoftVersion(int& version) = 0;
    /// 对应 IMotionControl.ExecCmd(string, MotionControl_Cmd_Param_Base)
    virtual std::unique_ptr<AxisControl_Cmd_Response_Base>
    execCmd(const std::string& cmdId, const AxisControl_Cmd_Param_Base& param) = 0;

    /// 对应 IMotionControl.SupportAxisNum
    virtual int supportAxisNum() const = 0;
    /// 卡标识（诊断 / 日志用）
    virtual std::string cardGuid() const = 0;

    /// 工程内适配：把"轴 GUID -> 物理轴号"绑给卡实现类，供 execCmd 内部按 GUID 寻址。
    /// 对应 G5 由 IniMotionCard(cardNo, byte[]) 配置建立轴表的方式；
    /// 各族实现类可覆盖，默认不做事（不强制每个实现都支持 GUID 寻址）。
    virtual void bindAxisGuid(int axis, const std::string& guid) {
        (void)axis;
        (void)guid;
    }
};

/// 通用设备接口，对应 Griffins.ImeIOT.Generic.ElectronicControl.IAnalogStateIOBase
/// （并合并 IGenericDevicePlugin 的 Name / Init）。
class IAnalogStateIOBase {
public:
    virtual ~IAnalogStateIOBase() = default;

    /// 对应 IGenericDevicePlugin.Name
    virtual std::string name() const = 0;
    virtual std::string deviceGuid() const = 0;
    /// 对应 IGenericDevicePlugin.Init(byte[])
    virtual int init(const std::string& cfg) = 0;

    /// 对应 IAnalogStateIOBase.StateChannelInfos / AnalogChannelInfos
    virtual std::vector<IoChannelInfo> stateChannelInfos() const = 0;
    virtual std::vector<IoChannelInfo> analogChannelInfos() const = 0;
    /// 对应 GetStateChannelInfo(string) / GetAnalogChannelInfo(string)
    virtual int getStateChannelInfo(const std::string& guid, IoChannelInfo& out) const = 0;
    virtual int getAnalogChannelInfo(const std::string& guid, IoChannelInfo& out) const = 0;

    /// 对应 ReadState / WriteState（数字量）
    virtual int readState(const std::string& guid, bool& value) = 0;
    virtual int writeState(const std::string& guid, bool value) = 0;
    /// 对应 ReadAnlog / WriteAnlog（模拟量；G5 原拼写即 Anlog）
    virtual int readAnlog(const std::string& guid, double& value) = 0;
    virtual int writeAnlog(const std::string& guid, double value) = 0;
};

/// 视觉驱动接口，对应 Griffins.ImeIOT.Generic.Vision.IVisionDriver。
class IVisionDriver {
public:
    virtual ~IVisionDriver() = default;
    virtual std::string visionGuid() const = 0;
    /// 对应 IVisionDriver.Init(byte[])
    virtual int init(const std::string& cfg) = 0;
    /// 对应 IVisionDriver.ExecCmd(string, Vision_Cmd_Param_Base)
    virtual std::unique_ptr<Vision_Cmd_Response_Base>
    execCmd(const std::string& cmdId, const Vision_Cmd_Param_Base& param) = 0;
};

}  // namespace hal
}  // namespace RTOSDevControlModule
