#pragma once

// ============================================================================
// 卡驱动 / 视觉驱动【共同落点】命令契约 —— 1:1 对应 G5 仓库与 Griffins 框架
//
// 框架层基类（对应 Griffins.ImeIOT.dll，命名空间 Griffins.ImeIOT.Generic）：
//   MotionControl_Cmd_Param_Base / MotionControl_Cmd_Response_Base
//   Vision_Cmd_Param_Base        / Vision_Cmd_Response_Base
//
// 业务/插件层契约（对应 G5 仓库 GKG.ElectronicControl、GKG.Vision）：
//   GKG.ElectronicControl/MotionControlCard/MotionControlCardCategoryContracts.cs
//   GKG.ElectronicControl/MotionControlCard/运控卡插件定义/MotionControlCategoryBaseCommandContracts.cs
//   GKG.ElectronicControl/MotionControlCard/运控卡插件定义/MotionControlCategoryACommandContracts.cs
//
// 术语映射：G5 全程用 MotionControl，本工程统一用 Axis（仅 Motion->Axis 一处差异），
//           其余【命令 ID 常量名、参数/响应类名与 G5 逐字一致】。
//
// 依赖方向（与 G5 一致）：本层是"卡插件公共契约"，位于底层；
//   业务层（DeviceControlModule）依赖本层，反向不依赖。
//   业务指令（DevControlCmdIDs）执行到最后一步，把业务参数转换成本层强类型参数，
//   经 IAxisControl::execCmd / IVisionDriver::execCmd 下发到卡或相机。
//
// 为什么单独有这一层（对应 G5 为什么有 MotionControlCategoryBaseCmdIds）：
//   C# 侧业务指令与卡驱动是"两套强类型"：DevControlCmd_Param_Base（业务）
//   与 MotionControl_Cmd_Param_Base（卡驱动）。业务指令里做一次转换，
//   这样多条业务指令可以落到同一个卡驱动命令（共同落点）。
// ============================================================================

#include <cstdint>
#include <string>
#include <vector>

namespace RTOSDevControlModule {
namespace hal {

// ---------------------------------------------------------------------------
// 运控卡类别（对应 MotionControlCardCategoryContracts）
// ---------------------------------------------------------------------------
struct AxisControlCardCategoryContracts {
    static constexpr const char* CategoryBase = "CategoryBase";
    static constexpr const char* CategoryA    = "CategoryA";
};

// ---------------------------------------------------------------------------
// 基础类别命令 ID（对应 MotionControlCategoryBaseCmdIds，35 条）
//   常量名 = G5 常量名（MotionCard -> AxisCard），取值 = G5 的 nameof 结果
// ---------------------------------------------------------------------------
struct AxisControlCategoryBaseCmdIds {
    static constexpr const char* IniAxisCard                    = "IniAxisCard";
    static constexpr const char* CloseAxisCard                  = "CloseAxisCard";
    static constexpr const char* SetFactoryParameters           = "SetFactoryParameters";
    static constexpr const char* GetCardSoftVersion             = "GetCardSoftVersion";
    static constexpr const char* LockAxis                       = "LockAxis";
    static constexpr const char* UnLockAxis                     = "UnLockAxis";
    static constexpr const char* GetAxisState                   = "GetAxisState";
    static constexpr const char* AbsoluteMove                   = "AbsoluteMove";
    static constexpr const char* RelativeMove                   = "RelativeMove";
    static constexpr const char* VelocityMove                   = "VelocityMove";
    static constexpr const char* AxisStop                       = "AxisStop";
    static constexpr const char* AxisHome                       = "AxisHome";
    static constexpr const char* AxisEnabled                    = "AxisEnabled";
    static constexpr const char* GetAxisPos                     = "GetAxisPos";
    static constexpr const char* SetAxisPos                     = "SetAxisPos";
    static constexpr const char* WaitAxisStop                   = "WaitAxisStop";
    static constexpr const char* ClearAxisAlarm                 = "ClearAxisAlarm";
    static constexpr const char* SetAxisSoftLimit               = "SetAxisSoftLimit";
    static constexpr const char* GetAxisSoftLimit               = "GetAxisSoftLimit";
    static constexpr const char* GetAxisPlanSpeed               = "GetAxisPlanSpeed";
    static constexpr const char* GetAxisActualSpeed             = "GetAxisActualSpeed";
    static constexpr const char* TwoAxisLinearInterpolation     = "TwoAxisLinearInterpolation";
    static constexpr const char* ThreeAxisLinearInterpolation   = "ThreeAxisLinearInterpolation";
    static constexpr const char* TwoAxisCircularInterpolation   = "TwoAxisCircularInterpolation";
    static constexpr const char* ThreeAxisCircularInterpolation = "ThreeAxisCircularInterpolation";
    static constexpr const char* SetAxisMoveParameter           = "SetAxisMoveParameter";
    static constexpr const char* GetInputState                  = "GetInputState";
    static constexpr const char* GetOutputState                 = "GetOutputState";
    static constexpr const char* GetInOutputState               = "GetInOutputState";
    static constexpr const char* SetOutputState                 = "SetOutputState";
    static constexpr const char* GetInputNum                    = "GetInputNum";
    static constexpr const char* GetOutputNum                   = "GetOutputNum";
    static constexpr const char* GetInOutputNum                 = "GetInOutputNum";
    static constexpr const char* SetInOutputNum                 = "SetInOutputNum";
    static constexpr const char* WaitCrdMoveDone                = "WaitCrdMoveDone";
};

// ---------------------------------------------------------------------------
// A 类别命令 ID（对应 MotionControlCategoryACmdIds，13 条）
// ---------------------------------------------------------------------------
struct AxisControlCategoryACmdIds {
    static constexpr const char* OnlineSpeedChange              = "OnlineSpeedChange";
    static constexpr const char* OnlineTargetPositionChange     = "OnlineTargetPositionChange";
    static constexpr const char* Set2DCompensationParameters    = "Set2DCompensationParameters";
    static constexpr const char* Set2DCompensationEnabled       = "Set2DCompensationEnabled";
    static constexpr const char* Get2DCompensationParameters    = "Get2DCompensationParameters";
    static constexpr const char* GetAbsoluteAxisPlanningTimeCmd = "GetAbsoluteAxisPlanningTimeCmd";
    static constexpr const char* SetPositionLatch               = "SetPositionLatch";
    static constexpr const char* SetPositionLatchEnabled        = "SetPositionLatchEnabled";
    static constexpr const char* GetPositionLatchResult         = "GetPositionLatchResult";
    static constexpr const char* ContinuousInterpolationAxis    = "ContinuousInterpolationAxis";
    static constexpr const char* PositionComparison2D          = "PositionComparison2D";
    static constexpr const char* ManualPositionComparison       = "ManualPositionComparison";
    static constexpr const char* StopManualPositionComparison   = "StopManualPositionComparison";
};

// ---------------------------------------------------------------------------
// 视觉驱动命令 ID（对应 GKG.Vision/VisionCmdIDs，9 条）
// ---------------------------------------------------------------------------
struct VisionCmdIds {
    static constexpr const char* GetFlyingRst       = "GetFlyingRst";
    static constexpr const char* GrabOne             = "GrabOne";
    static constexpr const char* CreateModel         = "CreateModel";
    static constexpr const char* SearchMark          = "SearchMark";
    static constexpr const char* SearchBlob          = "SearchBlob";
    static constexpr const char* CalibrateFor9Pt     = "CalibrateFor9Pt";
    static constexpr const char* CalibForFlying      = "CalibForFlying";
    static constexpr const char* CoordinateTransform = "CoordinateTransform";
    static constexpr const char* ScanCode            = "ScanCode";
};

// ===========================================================================
// 命令参数 / 响应基类
// ===========================================================================

/// 卡驱动命令参数基类，对应 MotionControl_Cmd_Param_Base。
/// 与业务层 DevControlCmdParamBase 同名语义：业务指令转换得到的卡驱动参数
/// 若必填字段缺失，把原因写进 bindError，execCmd 实现据此直接回失败响应。
class AxisControl_Cmd_Param_Base {
public:
    std::string bindError;  // 空表示绑定正常
    bool bindFailed() const { return !bindError.empty(); }
    virtual ~AxisControl_Cmd_Param_Base() = default;
};

/// 卡驱动命令响应基类，对应 MotionControl_Cmd_Response_Base。
/// 各命令的返回字段（AxisPos / Value / State / Version ...）在派生类里；
/// result 承载 G5 各 Response 的 Result 语义（0 = 成功，非 0 = 错误码）。
class AxisControl_Cmd_Response_Base {
public:
    int result = 0;
    std::string errorMsg;
    virtual ~AxisControl_Cmd_Response_Base() = default;
};

/// 视觉命令参数基类，对应 Vision_Cmd_Param_Base。
class Vision_Cmd_Param_Base {
public:
    std::string bindError;   // 空表示绑定正常
    std::string visionID;    // 视觉设备 GUID；留空表示用主视觉
    std::string cmdId;       // 视觉命令 ID（VisionCmdIds 常量）
    std::string modelName;   // 模板名 / 产品名
    std::string param1;      // 备用透传参数
    std::string param2;      // 备用透传参数
    bool bindFailed() const { return !bindError.empty(); }
    virtual ~Vision_Cmd_Param_Base() = default;
};

/// 视觉命令响应基类，对应 Vision_Cmd_Response_Base。
class Vision_Cmd_Response_Base {
public:
    int result = 0;
    std::string errorMsg;
    bool ok = false;
    std::string model;
    double offsetX = 0.0;
    double offsetY = 0.0;
    double angle = 0.0;
    std::string message;
    virtual ~Vision_Cmd_Response_Base() = default;
};

// ===========================================================================
// 基础类别：管理与轴锁（对应 G5 同名 Param / Response）
// ===========================================================================

class IniAxisCardCommandParam : public AxisControl_Cmd_Param_Base {
public:
    int cardNo = 0;             // 卡号
    std::string cfgInfo;        // 卡配置（G5 为 byte[]，工程内为配置串）
};

class CloseAxisCardCommandParam : public AxisControl_Cmd_Param_Base {
public:
    int cardNo = 0;
};

class SetFactoryParametersCmdParam : public AxisControl_Cmd_Param_Base {
public:
    std::string factoryParams;
};

class GetCardSoftVersionCommandParam : public AxisControl_Cmd_Param_Base {
};

class GetCardSoftVersionCommandResponse : public AxisControl_Cmd_Response_Base {
public:
    int version = 0;            // 对应 G5 的 Version
};

class LockAxisCommandParam : public AxisControl_Cmd_Param_Base {
public:
    int axis = 0;
    int timeOut = 0;
};

class LockAxisCommandResult : public AxisControl_Cmd_Response_Base {
public:
    std::string axisGuid;       // 对应 G5 的 AxisGuid
};

class UnLockAxisCommandParam : public AxisControl_Cmd_Param_Base {
public:
    std::string guid;
};

// ===========================================================================
// 基础类别：轴状态与位置（GUID 寻址，与 G5 的 ByGuid 变体一致）
// ===========================================================================

class GetAxisStateByGuidCommandParam : public AxisControl_Cmd_Param_Base {
public:
    std::string guid;
    uint8_t motionStatus = 0;   // 对应 G5 的 MotionControlAxisStatus
};

class GetAxisStateCommandResponse : public AxisControl_Cmd_Response_Base {
public:
    uint8_t state = 0;          // 五态位（对应 AxisStateBit）
};

class GetAxisPosByGuidCommandParam : public AxisControl_Cmd_Param_Base {
public:
    std::string guid;
};

class GetAxisPosCommandResponse : public AxisControl_Cmd_Response_Base {
public:
    double axisPos = 0.0;       // 对应 G5 的 AxisPos
};

class SetAxisPosCommandParam : public AxisControl_Cmd_Param_Base {
public:
    int axis = 0;
    double axisPos = 0.0;
    int positionType = 0;       // 对应 G5 的 MotionControlAxisPositionType
};

class SetAxisPosCommandResponse : public AxisControl_Cmd_Response_Base {
};

// ===========================================================================
// 基础类别：运动（共同落点核心，对应 G5 同名 Param）
// ===========================================================================

class AbsoluteMoveCommandParam : public AxisControl_Cmd_Param_Base {
public:
    std::string guid;
    int motionType = 0;
    double pos = 0.0;
    double startSpeed = 0.0;
    double maxSpeed = 0.0;
    double accTimeT = 0.0;
    double decTimeT = 0.0;
    double accTimeS = 0.0;
    double decTimeS = 0.0;
};

class AbsoluteMoveCommandResponse : public AxisControl_Cmd_Response_Base {
};

class RelativeMoveCommandParam : public AxisControl_Cmd_Param_Base {
public:
    std::string guid;
    int motionType = 0;
    double pos = 0.0;
    double startSpeed = 0.0;
    double maxSpeed = 0.0;
    double accTimeT = 0.0;
    double decTimeT = 0.0;
    double accTimeS = 0.0;
    double decTimeS = 0.0;
};

class RelativeMoveCommandResponse : public AxisControl_Cmd_Response_Base {
};

class VelocityMoveCommandParam : public AxisControl_Cmd_Param_Base {
public:
    std::string guid;
    int motionType = 0;
    double startSpeed = 0.0;
    double maxSpeed = 0.0;
    double accTimeS = 0.0;
    double decTimeS = 0.0;
};

class VelocityMoveCommandResponse : public AxisControl_Cmd_Response_Base {
};

class AxisStopCommandParam : public AxisControl_Cmd_Param_Base {
public:
    std::string guid;
    int stopType = 0;           // 对应 hal::StopType：0=减速停 1=急停
};

class AxisStopCommandResponse : public AxisControl_Cmd_Response_Base {
};

class AxisHomeCommandParam : public AxisControl_Cmd_Param_Base {
public:
    std::string guid;
};

class AxisHomeCommandResponse : public AxisControl_Cmd_Response_Base {
};

class AxisEnabledCommandParam : public AxisControl_Cmd_Param_Base {
public:
    std::string guid;
    bool enabled = false;
};

class AxisEnabledCommandResponse : public AxisControl_Cmd_Response_Base {
};

class WaitAxisStopCommandParam : public AxisControl_Cmd_Param_Base {
public:
    std::string guid;
    int timeOut = 0;
};

class WaitAxisStopCommandResponse : public AxisControl_Cmd_Response_Base {
};

class ClearAxisAlarmCommandParam : public AxisControl_Cmd_Param_Base {
public:
    std::string guid;
};

class ClearAxisAlarmCommandResponse : public AxisControl_Cmd_Response_Base {
};

// ===========================================================================
// 基础类别：多轴插补（共同落点，对应 G5 同名 Param）
// ===========================================================================

class TwoAxisLinearInterpolationCommandParam : public AxisControl_Cmd_Param_Base {
public:
    std::vector<std::string> guids;
    int coordinateSystemNo = 0;
    std::vector<double> targetPos;
    int motionType = 0;
    double startSpeed = 0.0;
    double maxSpeed = 0.0;
    double accTimeT = 0.0;
    double decTimeT = 0.0;
    double accTimeS = 0.0;
    double decTimeS = 0.0;
};

class TwoAxisLinearInterpolationCommandResponse : public AxisControl_Cmd_Response_Base {
};

class ThreeAxisLinearInterpolationCommandParam : public AxisControl_Cmd_Param_Base {
public:
    std::vector<std::string> guids;
    int coordinateSystemNo = 0;
    std::vector<double> targetPos;
    int motionType = 0;
    double startSpeed = 0.0;
    double maxSpeed = 0.0;
    double accTimeT = 0.0;
    double decTimeT = 0.0;
    double accTimeS = 0.0;
    double decTimeS = 0.0;
};

class ThreeAxisLinearInterpolationCommandResponse : public AxisControl_Cmd_Response_Base {
};

class TwoAxisCircularInterpolationCommandParam : public AxisControl_Cmd_Param_Base {
public:
    std::vector<std::string> guids;
    int coordinateSystemNo = 0;
    std::vector<double> targetPos;
    std::vector<double> centerCircle;
    int arcDirection = 0;
    int motionType = 0;
    double startSpeed = 0.0;
    double maxSpeed = 0.0;
    double accTimeT = 0.0;
    double decTimeT = 0.0;
    double accTimeS = 0.0;
    double decTimeS = 0.0;
};

class TwoAxisCircularInterpolationCommandResponse : public AxisControl_Cmd_Response_Base {
};

class ThreeAxisCircularInterpolationCommandParam : public AxisControl_Cmd_Param_Base {
public:
    std::vector<std::string> guids;
    int coordinateSystemNo = 0;
    std::vector<double> targetPos;
    std::vector<double> centerCircle;
    int arcDirection = 0;
    int motionType = 0;
    double startSpeed = 0.0;
    double maxSpeed = 0.0;
    double accTimeT = 0.0;
    double decTimeT = 0.0;
    double accTimeS = 0.0;
    double decTimeS = 0.0;
};

class ThreeAxisCircularInterpolationCommandResponse : public AxisControl_Cmd_Response_Base {
};

// ===========================================================================
// 基础类别：卡上 IO（对应 G5 的 GetInputState / SetOutputState 等）
// ===========================================================================

class GetInputStateCommandParam : public AxisControl_Cmd_Param_Base {
public:
    std::string channelGuid;
};

class GetInputStateCommandResponse : public AxisControl_Cmd_Response_Base {
public:
    bool state = false;
};

class GetOutputStateCommandParam : public AxisControl_Cmd_Param_Base {
public:
    std::string channelGuid;
};

class GetOutputStateCommandResponse : public AxisControl_Cmd_Response_Base {
public:
    bool state = false;
};

class GetInOutputStateCommandParam : public AxisControl_Cmd_Param_Base {
public:
    std::string channelGuid;
};

class GetInOutputStateCommandResponse : public AxisControl_Cmd_Response_Base {
public:
    bool state = false;
};

class SetOutputStateCommandParam : public AxisControl_Cmd_Param_Base {
public:
    std::string channelGuid;
    bool state = false;
};

class SetOutputStateCommandResponse : public AxisControl_Cmd_Response_Base {
};

class GetInputNumCommandParam : public AxisControl_Cmd_Param_Base {
};

class GetInputNumCommandResponse : public AxisControl_Cmd_Response_Base {
public:
    double value = 0.0;
};

class GetOutputNumCommandParam : public AxisControl_Cmd_Param_Base {
};

class GetOutputNumCommandResponse : public AxisControl_Cmd_Response_Base {
public:
    double value = 0.0;
};

class GetInOutputNumCommandParam : public AxisControl_Cmd_Param_Base {
};

class GetInOutputNumCommandResponse : public AxisControl_Cmd_Response_Base {
public:
    double value = 0.0;
};

class SetInOutputNumCommandParam : public AxisControl_Cmd_Param_Base {
};

class SetInOutputNumCommandResponse : public AxisControl_Cmd_Response_Base {
public:
    double result = 0.0;
};

// ===========================================================================
// A 类别：连续插补与位置比较（对应 G5 MotionControlCategoryACmdIds 落点）
// ===========================================================================

class ContinuousInterpolationAxisCmdParam : public AxisControl_Cmd_Param_Base {
public:
    std::vector<std::string> guids;
};

class ContinuousInterpolationAxisCommandResponse : public AxisControl_Cmd_Response_Base {
};

class PositionComparison2DCmdParam : public AxisControl_Cmd_Param_Base {
public:
    std::vector<std::string> guids;
};

class PositionComparison2DCommandResponse : public AxisControl_Cmd_Response_Base {
};

class ManualPositionComparisonCmdParam : public AxisControl_Cmd_Param_Base {
public:
    std::vector<std::string> guids;
};

class ManualPositionComparisonCommandResponse : public AxisControl_Cmd_Response_Base {
};

class StopManualPositionComparisonCmdParam : public AxisControl_Cmd_Param_Base {
public:
    std::vector<std::string> guids;
};

class StopManualPositionComparisonCommandResponse : public AxisControl_Cmd_Response_Base {
};

// ===========================================================================
// 视觉驱动参数（业务层视觉参数转换到本层，对应 G5 视觉指令子结构）
// ===========================================================================

/// 视觉命令参数（业务侧用法）：字段全部继承自 Vision_Cmd_Param_Base
/// （visionID / cmdId / modelName / param1 / param2），不重复定义以免遮蔽基类成员。
class VisionCommandParam : public Vision_Cmd_Param_Base {
};

/// 视觉命令响应（业务侧视觉结果的等价物）：字段全部继承自 Vision_Cmd_Response_Base
/// （result / errorMsg / ok / model / offsetX / offsetY / angle / message）。
class VisionCommandResponse : public Vision_Cmd_Response_Base {
};

}  // namespace hal
}  // namespace RTOSDevControlModule
