#pragma once

// ============================================================================
// 设备控制业务指令 ID —— 1:1 对应 G5 仓库
//   GKG.Robot.DevControlCmdIDs            （CategoryBasic，25 条）
//   GKG.Robot.DevControlCategoryACmdIDs   （CategoryA，4 条）
//
// 这是"设备控制业务指令"，区别于调试指令：
//   * 由配方 / 离线编程 / 机械模组流程唤起；
//   * 以"逻辑轴 GUID"寻址，经轴绑定表换算到物理轴；
//   * 参数/响应使用强类型结构（CommandParam / Response）；
//   * 最终统一落到卡驱动共同落点 MotionControlCategoryBaseCmdIds。
// ============================================================================

namespace RTOSDevControlModule {
namespace core {

// CategoryBasic：基础运控类别（对应 MotionControlCardCategoryContracts.CategoryBase）
struct DevControlCmdIDs {
    // ---- 单轴 ----
    static constexpr const char* SingleAxisGoHome        = "SingleAxisGoHome";
    static constexpr const char* SingleAxisAbsoluteMove  = "SingleAxisAbsoluteMove";
    static constexpr const char* SingleAxisRelativeMove  = "SingleAxisRelativeMove";
    static constexpr const char* SingleAxisStop          = "SingleAxisStop";
    static constexpr const char* SingleAxisVelocityMove  = "SingleAxisVelocityMove";

    // ---- 多轴插补 ----
    static constexpr const char* ThreeAxisCircularInterpolation = "ThreeAxisCircularInterpolation";
    static constexpr const char* ThreeAxisLinearInterpolation   = "ThreeAxisLinearInterpolation";
    static constexpr const char* TwoAxisCircularInterpolation   = "TwoAxisCircularInterpolation";
    static constexpr const char* TwoAxisLinearInterpolation     = "TwoAxisLinearInterpolation";

    // ---- 视觉 ----
    static constexpr const char* SearchMark          = "SearchMark";
    static constexpr const char* CalibForFlying      = "CalibForFlying";
    static constexpr const char* CalibrateFor9Pt     = "CalibrateFor9Pt";
    static constexpr const char* CoordinateTransform = "CoordinateTransform";
    static constexpr const char* CreateModel         = "CreateModel";
    static constexpr const char* GetFlyingRst        = "GetFlyingRst";
    static constexpr const char* GrabOne             = "GrabOne";
    static constexpr const char* ScanCode            = "ScanCode";
    static constexpr const char* SearchBlob          = "SearchBlob";
    static constexpr const char* SetIOInstance       = "SetIOInstance";

    // ---- IO ----
    static constexpr const char* SetIOOutput  = "SetIOOutput";
    static constexpr const char* GetIOInput   = "GetIOInput";
    static constexpr const char* WaitIOInput  = "WaitIOInput";

    // ---- RFID（串口设备路由）----
    static constexpr const char* ConnectRFID = "ConnectRFID";
    static constexpr const char* ReadRFID    = "ReadRFID";
    static constexpr const char* WriteRFID   = "WriteRFID";
};

// CategoryA：高级运控类别（连续插补 / 位置比较）
struct DevControlCategoryACmdIDs {
    static constexpr const char* ContinuousInterpolationMotion  = "ContinuousInterpolationMotion";
    static constexpr const char* PositionComparison2D           = "PositionComparison2D";
    static constexpr const char* ManualPositionComparison       = "ManualPositionComparison";
    static constexpr const char* StopManualPositionComparison   = "StopManualPositionComparison";
};

// 系统配置指令（非 G5 运动业务指令，而是 RTOSDevControlModule 的电气配置通道）：
//   上位机/项目工程把"换了什么卡、接了什么设备/视觉"以配置形式下发，
//   框架收到后经对应工厂增量注册驱动并刷新轴绑定表。前提是该型号的硬件
//   接口实现已通过工厂"接口注册表"注册（板级启动或扩展模块注册一次）。
struct SystemConfigCmdIDs {
    static constexpr const char* RegisterMotionCard = "RegisterMotionCard";  // 增量注册运控卡
    static constexpr const char* RegisterDevice     = "RegisterDevice";      // 增量注册设备
    static constexpr const char* RegisterVision     = "RegisterVision";      // 增量注册视觉
    static constexpr const char* QueryElectricalTopology = "QueryElectricalTopology";  // 查询当前电气拓扑
};

}  // namespace core
}  // namespace RTOSDevControlModule
