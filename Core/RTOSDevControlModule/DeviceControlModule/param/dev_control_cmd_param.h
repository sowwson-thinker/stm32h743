#pragma once

// ============================================================================
// 设备控制指令强类型参数 —— 1:1 对应 G5 的 DevControlCmd_Param_Base 派生类
//
//   GKG.Robot/CategoryBasicDevControl/DevControlCmdParamCategoryBasic.cs
//   GKG.Robot/CategoryADevControl/DevControlCmdParamCategoryA.cs
//   GKG/MotionCalculateParameters.cs        （MotionInstructionBase 及其派生）
//
// 为什么要有这一层：
//   TCP 报文本身仍是 JSON（与上位机的 CallForMMProcessCommand 外壳一致），
//   但【解包之后立刻在边界处转成本层强类型对象】，随后整条命令链（分发 ->
//   插件 -> 指令对象 -> 卡驱动共同落点）只在强类型字段上读写，内部不再传
//   JSON，也不再传任何键值字符串表。这与 C# 侧"反射反序列化成强类型对象"
//   的语义一致：改字段名有编译期约束，没有运行期字符串拼写风险。
//
// 命名：参数类名与 G5 逐字一致（SingleAxisAbsoluteMove_Param ...），
//       内层指令结构也与 G5 同名（AbsoluteMoveInstruction ...）；
//       成员名用工程统一的 camelCase（对应 G5 的 C# PascalCase 属性）。
// ============================================================================

#include <cstdint>
#include <string>
#include <vector>

namespace RTOSDevControlModule {
namespace core {

/// 设备控制指令参数基类，对应 C# DevControlCmd_Param_Base。
/// 业务字段在派生类里，基类只提供多态入口，外加一条"绑定期诊断"：
/// 绑定器在通讯边界把报文参数装进派生类时，若必填字段缺失（相当于 C# 反射
/// 反序列化失败），就把原因写进 bindError；执行层据此直接回错误结果，
/// 不必让每条指令重复写一遍参数校验。
class DevControlCmdParamBase {
public:
    std::string bindError;  // 空表示绑定正常

    bool bindFailed() const { return !bindError.empty(); }

    virtual ~DevControlCmdParamBase() = default;
};

// ---------------------------------------------------------------------------
// 内层运动指令结构，对应 G5 MotionInstructionBase 的派生（MotionCalculateParameters.cs）
// ---------------------------------------------------------------------------

/// 绝对运动指令，对应 AbsoluteMoveInstruction
struct AbsoluteMoveInstruction {
    std::string logicAxis;        // 逻辑轴 GUID
    double speed = 0.0;           // 速度
    double acceleration = 0.0;    // 加速度
    double targetPosition = 0.0;  // 目标位置
};

/// 相对运动指令，对应 RelativeMoveInstruction
struct RelativeMoveInstruction {
    std::string logicAxis;     // 逻辑轴 GUID
    double speed = 0.0;        // 速度
    double acceleration = 0.0; // 加速度
    double distance = 0.0;     // 相对位移
};

/// 连续（Jog）运动指令，对应 ContinueMoveInstruction
struct ContinueMoveInstruction {
    std::string logicAxis;     // 逻辑轴 GUID
    double speed = 0.0;        // 速度
    double acceleration = 0.0; // 加速度
};

/// 停止运动指令，对应 StopMoveInstruction。
/// stopType 取 G5 MotionControlAxisStopTypeConstants：0=ImmediateStop，1=DecelerationStop。
struct StopMoveInstruction {
    std::string logicAxis;              // 逻辑轴 GUID
    int motionControlAxisStopType = 0;  // 默认 0：立即停止
};

// ---------------------------------------------------------------------------
// 多轴插补参数，对应 MultiAxisInterpolationParamBase / CircularInterpolationParam
// ---------------------------------------------------------------------------

struct MultiAxisInterpolationParamBase {
    int coordinateSystemNo = 0;          // 坐标系号
    std::vector<std::string> axisGuids;  // 参与插补的逻辑轴 GUID
    std::vector<double> targetPosition;  // 各轴目标位置
    double speed = 0.0;                  // 速度
    double acceleration = 0.0;           // 加速度
};

struct CircularInterpolationParam : MultiAxisInterpolationParamBase {
    int arcDirection = 0;                // 圆弧方向（顺时针 / 逆时针）
    std::vector<double> centerPosition;  // 圆心位置
};

struct TwoAxisLinearInterpolationParam : MultiAxisInterpolationParamBase {};
struct ThreeAxisLinearInterpolationParam : MultiAxisInterpolationParamBase {};
struct TwoAxisCircularInterpolationParam : CircularInterpolationParam {};
struct ThreeAxisCircularInterpolationParam : CircularInterpolationParam {};

// ---------------------------------------------------------------------------
// CategoryBasic 单轴指令参数（5 条）
// ---------------------------------------------------------------------------

/// 单轴回零参数，对应 SingleAxisGoHome_Param
class SingleAxisGoHome_Param : public DevControlCmdParamBase {
public:
    std::string axisGuid;  // 要回零的逻辑轴 GUID
};

/// 单轴绝对移动参数，对应 SingleAxisAbsoluteMove_Param
class SingleAxisAbsoluteMove_Param : public DevControlCmdParamBase {
public:
    AbsoluteMoveInstruction commandParam;
};

/// 单轴相对移动参数，对应 SingleAxisRelativeMove_Param
class SingleAxisRelativeMove_Param : public DevControlCmdParamBase {
public:
    RelativeMoveInstruction commandParam;
};

/// 单轴连续移动参数，对应 SingleAxisVelocityMove_Param
class SingleAxisVelocityMove_Param : public DevControlCmdParamBase {
public:
    ContinueMoveInstruction commandParam;
};

/// 单轴停止参数，对应 SingleAxisStop_Param
class SingleAxisStop_Param : public DevControlCmdParamBase {
public:
    StopMoveInstruction commandParam;
};

// ---------------------------------------------------------------------------
// CategoryBasic 多轴插补指令参数（4 条）
// ---------------------------------------------------------------------------

/// 两轴直线插补参数，对应 TwoAxisLinearInterpolation_Param
class TwoAxisLinearInterpolation_Param : public DevControlCmdParamBase {
public:
    TwoAxisLinearInterpolationParam commandParam;
};

/// 两轴圆弧插补参数，对应 TwoAxisCircularInterpolation_Param
class TwoAxisCircularInterpolation_Param : public DevControlCmdParamBase {
public:
    TwoAxisCircularInterpolationParam commandParam;
};

/// 三轴直线插补参数，对应 ThreeAxisLinearInterpolation_Param
class ThreeAxisLinearInterpolation_Param : public DevControlCmdParamBase {
public:
    ThreeAxisLinearInterpolationParam commandParam;
};

/// 三轴圆弧插补参数，对应 ThreeAxisCircularInterpolation_Param
class ThreeAxisCircularInterpolation_Param : public DevControlCmdParamBase {
public:
    ThreeAxisCircularInterpolationParam commandParam;
};

// ---------------------------------------------------------------------------
// CategoryBasic 视觉指令参数（10 条）
//
// 对应 G5 的 VisionParam_Base + 各指令 _Param。G5 里每条视觉指令的 CommandParam
// 各有自己的子结构（SearchMarkParams / SearchBlobParams / ScanCodeParams ...）；
// 本框架里这些子结构共用一个 VisionCommandParam，字段按现场实际下发内容选取，
// 需要更多视觉字段时在此一处扩展即可，命令层与网络层都不用动。
// ---------------------------------------------------------------------------

/// 视觉指令参数共同基类，对应 VisionParam_Base
class VisionParamBase : public DevControlCmdParamBase {
public:
    std::string visionID;  // 视觉分析设备 GUID；留空表示用电气配置里的主视觉
};

/// 视觉指令的 CommandParam（合并承载各视觉指令的子结构字段）
struct VisionCommandParam {
    std::string modelName;     // 模板名 / 产品名
    std::string param1;        // 备用透传参数（角点标定、扫码配置等）
    std::string param2;        // 备用透传参数
};

/// 模板匹配参数，对应 SearchMark_Param
class SearchMark_Param : public VisionParamBase {
public:
    VisionCommandParam commandParam;
};

/// 9 点标定参数，对应 CalibrateFor9Pt_Param
class CalibrateFor9Pt_Param : public VisionParamBase {
public:
    VisionCommandParam commandParam;
};

/// 飞行拍摄标定参数，对应 CalibForFlying_Param
class CalibForFlying_Param : public VisionParamBase {
public:
    VisionCommandParam commandParam;
};

/// 坐标变换参数，对应 CoordinateTransform_Param
class CoordinateTransform_Param : public VisionParamBase {
public:
    VisionCommandParam commandParam;
};

/// 建模参数，对应 CreateModel_Param
class CreateModel_Param : public VisionParamBase {
public:
    VisionCommandParam commandParam;
};

/// 飞行拍摄结果查询参数，对应 GetFlyingRst_Param
class GetFlyingRst_Param : public VisionParamBase {};

/// 抓取结果参数，对应 GrabOne_Param
class GrabOne_Param : public VisionParamBase {};

/// 扫码参数，对应 ScanCode_Param
class ScanCode_Param : public VisionParamBase {
public:
    VisionCommandParam commandParam;
};

/// Blob 分析参数，对应 SearchBlob_Param
class SearchBlob_Param : public VisionParamBase {
public:
    VisionCommandParam commandParam;
};

/// IO 实例设置参数，对应 SetIOInstance_Param
class SetIOInstance_Param : public VisionParamBase {
public:
    VisionCommandParam commandParam;
};

// ---------------------------------------------------------------------------
// CategoryBasic IO 指令参数（3 条）
// ---------------------------------------------------------------------------

/// 输出置位参数，对应 SetIOOutput_Param
class SetIOOutput_Param : public DevControlCmdParamBase {
public:
    std::string ioGuid;       // IO 点位 GUID
    bool level = false;       // 目标电平
};

/// 输入读取参数，对应 GetIOInput_Param
class GetIOInput_Param : public DevControlCmdParamBase {
public:
    std::string ioGuid;       // IO 点位 GUID
};

/// 输入等待参数，对应 WaitIOInput_Param
class WaitIOInput_Param : public DevControlCmdParamBase {
public:
    std::string ioGuid;           // IO 点位 GUID
    bool level = false;           // 期望电平
    int timeoutMs = 3000;         // 等待超时（毫秒）
    int pollIntervalMs = 10;      // 轮询间隔（毫秒）
};

// ---------------------------------------------------------------------------
// CategoryBasic RFID 指令参数（3 条）
// ---------------------------------------------------------------------------

/// 连接 RFID 读头参数，对应 ConnectRFID_Param
class ConnectRFID_Param : public DevControlCmdParamBase {
public:
    int deviceAddress = 0;  // 读头在通信链路上的设备地址
};

/// 读 RFID 标签内存参数，对应 ReadRFID_Param
class ReadRFID_Param : public DevControlCmdParamBase {
public:
    int deviceAddress = 0;              // 读头设备地址（非标签存储地址）
    int startRegisterAddress = 0;       // 标签内存起始寄存器地址
    int registerCount = 0;              // 连续读取寄存器数量
};

/// 写 RFID 标签内存参数，对应 WriteRFID_Param
class WriteRFID_Param : public DevControlCmdParamBase {
public:
    int deviceAddress = 0;              // 读头设备地址（非标签存储地址）
    int startRegisterAddress = 0;       // 标签内存起始寄存器地址
    int registerCount = 0;              // 连续写入寄存器数量
    std::vector<uint8_t> data;          // 待写入原始字节（长度 = 寄存器数 × 2）
};

// ---------------------------------------------------------------------------
// CategoryA 高级运控指令参数（4 条）
//
// 对应 A 类运控卡的连续插补 / 位置比较。这些指令的 CommandParam 子结构
// （ContinuousInterpolationMotionCmdParam / PositionComparison2DCmdParam ...）
// 在 G5 里结构很重，这里同样用一个 A 类指令参数结构承载现场实际下发字段，
// 需要更多字段时在此一处扩展。
// ---------------------------------------------------------------------------

/// A 类指令的 CommandParam（合并承载连续插补 / 位置比较的子结构字段）
struct CategoryACommandParam {
    std::vector<std::string> axisGuids;  // 参与轴
    std::vector<double> targetPosition;  // 目标位置
    double speed = 0.0;                  // 速度
    double acceleration = 0.0;           // 加速度
};

/// 连续插补运动参数，对应 ContinuousInterpolationMotion_Param
class ContinuousInterpolationMotion_Param : public DevControlCmdParamBase {
public:
    CategoryACommandParam commandParam;
};

/// 2D 位置比较参数，对应 PositionComparison2D_Param
class PositionComparison2D_Param : public DevControlCmdParamBase {
public:
    CategoryACommandParam commandParam;
};

/// 手动位置比较参数，对应 ManualPositionComparison_Param
class ManualPositionComparison_Param : public DevControlCmdParamBase {
public:
    CategoryACommandParam commandParam;
};

/// 停止位置比较参数，对应 StopPositionComparison_Param
class StopPositionComparison_Param : public DevControlCmdParamBase {
public:
    CategoryACommandParam commandParam;
};

// ---------------------------------------------------------------------------
// 系统配置指令参数（本框架的电气配置通道，非 G5 运动业务指令）
// ---------------------------------------------------------------------------

/// 增量注册运控卡参数（对应 SystemConfigCmdIDs::RegisterMotionCard）
/// 注意：参数里【不存在】总线维度 —— 走哪条通信方式由装配期的项目配置决定。
class RegisterMotionCard_Param : public DevControlCmdParamBase {
public:
    std::string cardGuid;                 // 卡 GUID
    std::string cardName;                 // 卡名称（日志用）
    std::string cardType;                 // 卡型号（选定接口实现类）
    int axisCount = 0;                    // 轴数量
    std::vector<std::string> axisGuids;    // 各轴逻辑轴 GUID
    std::vector<std::string> axisAliases;  // 各轴别名（日志用，可空）
    std::vector<int> axisIndexes;          // 各轴在卡上的物理轴号
};

/// 增量注册设备参数（对应 SystemConfigCmdIDs::RegisterDevice）
class RegisterDevice_Param : public DevControlCmdParamBase {
public:
    std::string deviceGuid;  // 设备 GUID
    std::string deviceName;  // 设备名称
    std::string deviceType;  // 设备型号（选定接口实现类）
};

/// 增量注册视觉参数（对应 SystemConfigCmdIDs::RegisterVision）
class RegisterVision_Param : public DevControlCmdParamBase {
public:
    std::string visionGuid;  // 视觉 GUID
    std::string visionName;  // 视觉名称
    std::string visionType;  // 视觉型号（选定接口实现类）
};

/// 查询电气拓扑参数（对应 SystemConfigCmdIDs::QueryElectricalTopology，无业务参数）
class QueryElectricalTopology_Param : public DevControlCmdParamBase {};

}  // namespace core
}  // namespace RTOSDevControlModule
