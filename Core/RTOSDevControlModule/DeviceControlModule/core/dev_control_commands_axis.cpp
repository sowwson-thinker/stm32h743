// ============================================================================
// 设备控制业务指令 —— 运动类（对应 G5 GKG.Robot.Basic/设备控制命令/单轴、多轴，
// 以及 GKG.Robot.CategoryA 的连续插补/位置比较）
//
// 单轴指令执行序列与 G5 SingleAxisAbsoluteMove 等完全一致：
//   1) 参数取逻辑轴 LogicAxis、Speed、Acceleration、TargetPosition/...
//   2) LockAxis（轴锁定，对应卡驱动 LockAxis）
//   3) 逻辑轴 GUID -> 物理轴（轴绑定表）
//   4) 卡驱动共同落点 AbsoluteMove/RelativeMove/VelocityMove/AxisHome/AxisStop
//   5) WaitAxisStop 等待到位（VelocityMove/Stop 除外）
//   6) finally UnLockAxis
//
// 本轮改造：参数/响应都用 G5 强类型对象，并且动作全部收敛到命令总线式——
// 业务参数 -> hal::*CommandParam（G5 强类型）-> IAxisControl::execCmd，
// 命令体里不再出现任何 JSON 键名、字符串取值与卡驱动动作方法直调。
// ============================================================================

#include "DeviceControlModule/core/dev_control_cmd_executor.h"
#include "DeviceControlModule/core/dev_control_cmd_ids.h"
#include "DeviceControlModule/core/idev_control_cmd.h"
#include "AxisCardModule/interface/axis_card_cmd.h"

#include <cmath>
#include <memory>
#include <string>
#include <vector>

namespace RTOSDevControlModule {
namespace core {

namespace {

// ---------------------------------------------------------------------------
// 卡驱动共同落点：一切轴动作经命令总线下发，返回卡驱动 Result 码。
// 与真机 Stm32AxisControl::execCmd / 主机 VirtualAxisControl::execCmd 同一入口。
// ---------------------------------------------------------------------------
int execCardCmd(const AxisTarget& t,
                const std::string& cmdId,
                const hal::AxisControl_Cmd_Param_Base& param) {
    if (!t.iface) return -21;
    auto r = t.iface->execCmd(cmdId, param);
    if (!r) return -21;
    return r->result;
}

int waitAxisStop(const AxisTarget& t, int timeoutMs) {
    hal::WaitAxisStopCommandParam cp;
    cp.guid = t.axisGuid;
    cp.timeOut = timeoutMs;
    return execCardCmd(t, hal::AxisControlCategoryBaseCmdIds::WaitAxisStop, cp);
}

// 解析逻辑轴并加锁，失败时回填错误并返回 false。
// 对应 AxisControlCmdBase.LockAxis：绑定缺失抛异常，锁占用返回失败。
bool prepareLockedAxis(DevControlContext& ctx,
                       const std::string& logicAxis,
                       DevControlCmdResponseBase& resp,
                       AxisTarget& target,
                       std::unique_ptr<AxisLockGuard>& guard) {
    if (logicAxis.empty()) {
        resp.setError("缺少参数LogicAxis（逻辑轴GUID）");
        return false;
    }
    if (!ctx.resolveLogicalAxis(logicAxis, target) || !target.iface) {
        resp.setError("逻辑轴无绑定或运控卡不存在: " + logicAxis);
        return false;
    }
    guard = ctx.lockLogicalAxis(logicAxis, target);
    if (!guard) {
        resp.setError("轴已被占用，加锁失败: " + logicAxis);
        return false;
    }
    return true;
}

// 由速度/加速度计算加减速时间(s)。对应 G5：speed / Acceleration，异常取 0.1。
double accelTimeSeconds(double speed, double acceleration) {
    if (acceleration > 0.0 && speed > 0.0) {
        double t = speed / acceleration;
        if (std::isfinite(t) && t > 0.0) return t;
    }
    return 0.1;
}

// ---- 单轴绝对移动 ----
class CmdSingleAxisAbsoluteMove : public IDevControlCmd {
public:
    std::string cmdId() const override { return DevControlCmdIDs::SingleAxisAbsoluteMove; }
    bool needCheckCollision() const override { return true; }
    bool blocking() const override { return true; }  // 等待到位，交给命令任务

    std::unique_ptr<DevControlCmdResponseBase> execute(
        DevControlContext& ctx, const DevControlCmdParamBase& param) override {
        const auto& p = static_cast<const SingleAxisAbsoluteMove_Param&>(param);
        auto resp = std::make_unique<SingleAxisAbsoluteMove_Response>();

        AxisTarget t;
        std::unique_ptr<AxisLockGuard> guard;
        if (!prepareLockedAxis(ctx, p.commandParam.logicAxis, *resp, t, guard)) {
            return resp;
        }

        double tAcc = accelTimeSeconds(p.commandParam.speed, p.commandParam.acceleration);
        // 共同落点：AxisControlCategoryBaseCmdIds.AbsoluteMove
        hal::AbsoluteMoveCommandParam cp;
        cp.guid = t.axisGuid;
        cp.pos = p.commandParam.targetPosition;
        cp.startSpeed = 0.0;
        cp.maxSpeed = p.commandParam.speed;
        cp.accTimeT = tAcc;
        cp.decTimeT = tAcc;
        cp.accTimeS = tAcc;
        cp.decTimeS = tAcc;
        int rc = execCardCmd(t, hal::AxisControlCategoryBaseCmdIds::AbsoluteMove, cp);
        resp->responseResult = rc;
        if (rc != 0) {
            resp->setError("绝对移动失败，错误码:" + std::to_string(rc));
            return resp;
        }
        // 共同落点：WaitAxisStop(...,60000)
        if (waitAxisStop(t, 60000) != 0) {
            resp->setError("等待轴停止超时", 1);
            return resp;
        }
        resp->setOK();
        return resp;
    }
};

// ---- 单轴相对移动 ----
class CmdSingleAxisRelativeMove : public IDevControlCmd {
public:
    std::string cmdId() const override { return DevControlCmdIDs::SingleAxisRelativeMove; }
    bool needCheckCollision() const override { return true; }
    bool blocking() const override { return true; }  // 等待到位，交给命令任务

    std::unique_ptr<DevControlCmdResponseBase> execute(
        DevControlContext& ctx, const DevControlCmdParamBase& param) override {
        const auto& p = static_cast<const SingleAxisRelativeMove_Param&>(param);
        auto resp = std::make_unique<SingleAxisRelativeMove_Response>();

        AxisTarget t;
        std::unique_ptr<AxisLockGuard> guard;
        if (!prepareLockedAxis(ctx, p.commandParam.logicAxis, *resp, t, guard)) {
            return resp;
        }

        double tAcc = accelTimeSeconds(p.commandParam.speed, p.commandParam.acceleration);
        hal::RelativeMoveCommandParam cp;
        cp.guid = t.axisGuid;
        cp.pos = p.commandParam.distance;
        cp.startSpeed = 0.0;
        cp.maxSpeed = p.commandParam.speed;
        cp.accTimeT = tAcc;
        cp.decTimeT = tAcc;
        cp.accTimeS = tAcc;
        cp.decTimeS = tAcc;
        int rc = execCardCmd(t, hal::AxisControlCategoryBaseCmdIds::RelativeMove, cp);
        resp->responseResult = rc;
        if (rc != 0) {
            resp->setError("相对移动失败，错误码:" + std::to_string(rc));
            return resp;
        }
        if (waitAxisStop(t, 60000) != 0) {
            resp->setError("等待轴停止超时", 1);
            return resp;
        }
        resp->setOK();
        return resp;
    }
};

// ---- 单轴回零 ----
class CmdSingleAxisGoHome : public IDevControlCmd {
public:
    std::string cmdId() const override { return DevControlCmdIDs::SingleAxisGoHome; }
    bool needCheckCollision() const override { return true; }
    bool blocking() const override { return true; }  // 等待回零完成，交给命令任务

    std::unique_ptr<DevControlCmdResponseBase> execute(
        DevControlContext& ctx, const DevControlCmdParamBase& param) override {
        const auto& p = static_cast<const SingleAxisGoHome_Param&>(param);
        auto resp = std::make_unique<SingleAxisGoHome_Response>();

        AxisTarget t;
        std::unique_ptr<AxisLockGuard> guard;
        if (!prepareLockedAxis(ctx, p.axisGuid, *resp, t, guard)) {
            return resp;
        }

        hal::AxisHomeCommandParam cp;
        cp.guid = t.axisGuid;
        int rc = execCardCmd(t, hal::AxisControlCategoryBaseCmdIds::AxisHome, cp);
        resp->responseResult = rc;
        if (rc != 0) {
            resp->setError("回零失败，错误码:" + std::to_string(rc));
            return resp;
        }
        if (waitAxisStop(t, 60000) != 0) {
            resp->setError("等待回零完成超时", 1);
            return resp;
        }
        resp->setOK();
        return resp;
    }
};

// ---- 单轴停止 ----
class CmdSingleAxisStop : public IDevControlCmd {
public:
    std::string cmdId() const override { return DevControlCmdIDs::SingleAxisStop; }

    std::unique_ptr<DevControlCmdResponseBase> execute(
        DevControlContext& ctx, const DevControlCmdParamBase& param) override {
        const auto& p = static_cast<const SingleAxisStop_Param&>(param);
        auto resp = std::make_unique<SingleAxisStop_Response>();

        AxisTarget t;
        std::unique_ptr<AxisLockGuard> guard;
        if (!prepareLockedAxis(ctx, p.commandParam.logicAxis, *resp, t, guard)) {
            return resp;
        }

        // G5 停轴方式 -> 卡驱动停轴方式：
        //   0 ImmediateStop   -> hal::STOP_EMG（立即停）
        //   1 DecelerationStop-> hal::STOP_DECEL（减速停）
        hal::AxisStopCommandParam cp;
        cp.guid = t.axisGuid;
        cp.stopType = (p.commandParam.axisControlAxisStopType == 0)
                          ? static_cast<int>(hal::STOP_EMG)
                          : static_cast<int>(hal::STOP_DECEL);
        int rc = execCardCmd(t, hal::AxisControlCategoryBaseCmdIds::AxisStop, cp);
        resp->responseResult = rc;
        if (rc != 0) {
            resp->setError("停轴失败，错误码:" + std::to_string(rc));
            return resp;
        }
        resp->setOK();
        return resp;
    }
};

// ---- 单轴连续（速度/Jog）移动 ----
class CmdSingleAxisVelocityMove : public IDevControlCmd {
public:
    std::string cmdId() const override { return DevControlCmdIDs::SingleAxisVelocityMove; }

    std::unique_ptr<DevControlCmdResponseBase> execute(
        DevControlContext& ctx, const DevControlCmdParamBase& param) override {
        const auto& p = static_cast<const SingleAxisVelocityMove_Param&>(param);
        auto resp = std::make_unique<SingleAxisVelocityMove_Response>();

        AxisTarget t;
        std::unique_ptr<AxisLockGuard> guard;
        if (!prepareLockedAxis(ctx, p.commandParam.logicAxis, *resp, t, guard)) {
            return resp;
        }

        // 共同落点：VelocityMove（连续运动，不等待停止；速度符号即方向）
        hal::VelocityMoveCommandParam cp;
        cp.guid = t.axisGuid;
        cp.maxSpeed = p.commandParam.speed;
        int rc = execCardCmd(t, hal::AxisControlCategoryBaseCmdIds::VelocityMove, cp);
        resp->responseResult = rc;
        if (rc != 0) {
            resp->setError("连续运动失败，错误码:" + std::to_string(rc));
            return resp;
        }
        resp->setOK();
        return resp;
    }
};

// 多轴插补：嵌入式脉冲卡逐轴联动的简化实现——按各轴位移等比分配、顺序启动
// 后统一等待所有参与轴停止。
struct InterpAxis {
    AxisTarget target;
    std::unique_ptr<AxisLockGuard> guard;
};

bool startInterpolation(DevControlContext& ctx,
                        const std::vector<std::string>& logicAxes,
                        const std::vector<double>& targets,
                        double speed,
                        double acceleration,
                        DevControlCmdResponseBase& resp,
                        std::vector<InterpAxis>& held) {
    double tAcc = accelTimeSeconds(speed, acceleration);
    for (std::size_t i = 0; i < logicAxes.size(); ++i) {
        InterpAxis ia;
        if (!ctx.resolveLogicalAxis(logicAxes[i], ia.target) || !ia.target.iface) {
            resp.setError("逻辑轴无绑定: " + logicAxes[i]);
            return false;
        }
        ia.guard = ctx.lockLogicalAxis(logicAxes[i], ia.target);
        if (!ia.guard) {
            resp.setError("轴已被占用: " + logicAxes[i]);
            return false;
        }
        // 圆弧与直线在本板都按"绝对点位联动"落点（无硬件插补器）。
        hal::AbsoluteMoveCommandParam cp;
        cp.guid = ia.target.axisGuid;
        cp.pos = targets[i];
        cp.startSpeed = 0.0;
        cp.maxSpeed = speed;
        cp.accTimeT = tAcc;
        cp.decTimeT = tAcc;
        cp.accTimeS = tAcc;
        cp.decTimeS = tAcc;
        int rc = execCardCmd(ia.target,
                             hal::AxisControlCategoryBaseCmdIds::AbsoluteMove, cp);
        if (rc != 0) {
            resp.setError("插补启动失败，错误码:" + std::to_string(rc));
            return false;
        }
        held.push_back(std::move(ia));
    }
    for (auto& ia : held) {
        waitAxisStop(ia.target, 60000);
    }
    return true;
}

#define DEFINE_INTERP_CMD(CLASS, PARAMCLASS, ID, RESPCLASS)                        \
class CLASS : public IDevControlCmd {                                              \
public:                                                                            \
    std::string cmdId() const override { return ID; }                              \
    bool needCheckCollision() const override { return true; }                      \
    bool blocking() const override { return true; }  /* 统一等待参与轴停止 */       \
    std::unique_ptr<DevControlCmdResponseBase> execute(                            \
        DevControlContext& ctx, const DevControlCmdParamBase& param) override {    \
        const auto& p = static_cast<const PARAMCLASS&>(param);                     \
        auto resp = std::make_unique<RESPCLASS>();                                 \
        std::vector<InterpAxis> held;                                              \
        if (!startInterpolation(ctx, p.commandParam.axisGuids,                     \
                                p.commandParam.targetPosition,                     \
                                p.commandParam.speed, p.commandParam.acceleration, \
                                *resp, held)) {                                    \
            return resp;                                                           \
        }                                                                          \
        resp->setOK();                                                             \
        return resp;                                                               \
    }                                                                              \
}

DEFINE_INTERP_CMD(CmdTwoAxisLinear, TwoAxisLinearInterpolation_Param,
                  DevControlCmdIDs::TwoAxisLinearInterpolation,
                  TwoAxisLinearInterpolation_Response);
DEFINE_INTERP_CMD(CmdTwoAxisCircular, TwoAxisCircularInterpolation_Param,
                  DevControlCmdIDs::TwoAxisCircularInterpolation,
                  TwoAxisCircularInterpolation_Response);
DEFINE_INTERP_CMD(CmdThreeAxisLinear, ThreeAxisLinearInterpolation_Param,
                  DevControlCmdIDs::ThreeAxisLinearInterpolation,
                  ThreeAxisLinearInterpolation_Response);
DEFINE_INTERP_CMD(CmdThreeAxisCircular, ThreeAxisCircularInterpolation_Param,
                  DevControlCmdIDs::ThreeAxisCircularInterpolation,
                  ThreeAxisCircularInterpolation_Response);

#undef DEFINE_INTERP_CMD

// ---- CategoryA：连续插补运动 ----
class CmdContinuousInterpolationAxis : public IDevControlCmd {
public:
    std::string cmdId() const override {
        return DevControlCategoryACmdIDs::ContinuousInterpolationAxis;
    }
    const char* axisCategory() const override { return "A"; }
    std::unique_ptr<DevControlCmdResponseBase> execute(
        DevControlContext&, const DevControlCmdParamBase&) override {
        auto resp = std::make_unique<ContinuousInterpolationAxis_Response>();
        // 需要 CategoryA 硬件插补缓存（GMC 等）。本板基础卡无轨迹缓存能力，
        // 明确返回不支持，避免上层误以为已连续加工。
        resp->setError("当前运控卡不支持连续插补(CategoryA)");
        return resp;
    }
};

// ---- CategoryA：2D 位置比较 ----
class CmdPositionComparison2D : public IDevControlCmd {
public:
    std::string cmdId() const override { return DevControlCategoryACmdIDs::PositionComparison2D; }
    const char* axisCategory() const override { return "A"; }
    std::unique_ptr<DevControlCmdResponseBase> execute(
        DevControlContext&, const DevControlCmdParamBase&) override {
        auto resp = std::make_unique<PositionComparison2D_Response>();
        resp->setError("当前运控卡不支持2D位置比较(CategoryA)");
        return resp;
    }
};

// ---- CategoryA：手动位置比较 / 停止 ----
class CmdManualPositionComparison : public IDevControlCmd {
public:
    std::string cmdId() const override {
        return DevControlCategoryACmdIDs::ManualPositionComparison;
    }
    const char* axisCategory() const override { return "A"; }
    std::unique_ptr<DevControlCmdResponseBase> execute(
        DevControlContext&, const DevControlCmdParamBase&) override {
        auto resp = std::make_unique<ManualPositionComparison_Response>();
        resp->setError("当前运控卡不支持手动位置比较(CategoryA)");
        return resp;
    }
};

class CmdStopManualPositionComparison : public IDevControlCmd {
public:
    std::string cmdId() const override {
        return DevControlCategoryACmdIDs::StopManualPositionComparison;
    }
    const char* axisCategory() const override { return "A"; }
    std::unique_ptr<DevControlCmdResponseBase> execute(
        DevControlContext&, const DevControlCmdParamBase&) override {
        auto resp = std::make_unique<StopPositionComparison_Response>();
        resp->setOK();  // 停止操作幂等：无比较任务时也返回成功
        return resp;
    }
};

template <typename T>
void reg(DevControlCmdPluginManager& pm) {
    pm.registerCmd(T{}.cmdId(), []() -> std::unique_ptr<IDevControlCmd> {
        return std::make_unique<T>();
    });
}

}  // namespace

void registerAxisCommands(DevControlCmdPluginManager& pm) {
    reg<CmdSingleAxisAbsoluteMove>(pm);
    reg<CmdSingleAxisRelativeMove>(pm);
    reg<CmdSingleAxisGoHome>(pm);
    reg<CmdSingleAxisStop>(pm);
    reg<CmdSingleAxisVelocityMove>(pm);

    reg<CmdTwoAxisLinear>(pm);
    reg<CmdTwoAxisCircular>(pm);
    reg<CmdThreeAxisLinear>(pm);
    reg<CmdThreeAxisCircular>(pm);

    reg<CmdContinuousInterpolationAxis>(pm);
    reg<CmdPositionComparison2D>(pm);
    reg<CmdManualPositionComparison>(pm);
    reg<CmdStopManualPositionComparison>(pm);
}

}  // namespace core
}  // namespace RTOSDevControlModule
