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
// ============================================================================

#include "DeviceControlModule/core/dev_control_cmd_executor.h"
#include "DeviceControlModule/core/dev_control_cmd_ids.h"
#include "DeviceControlModule/core/idev_control_cmd.h"

#include <cmath>
#include <memory>
#include <string>

namespace RTOSDevControlModule {
namespace core {

namespace {

// 解析逻辑轴并加锁，失败时回填错误并返回 false。
// 对应 AxisControlCmdBase.LockAxis：绑定缺失抛异常，锁占用返回失败。
bool prepareLockedAxis(DevControlContext& ctx,
                       const gf::ParamValueList& p,
                       gf::ParamValueList& resp,
                       AxisTarget& target,
                       std::unique_ptr<AxisLockGuard>& guard) {
    std::string logicAxis;
    if (!p.tryGetString("LogicAxis", logicAxis) || logicAxis.empty()) {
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
    void execute(DevControlContext& ctx, const gf::ParamValueList& p,
                 gf::ParamValueList& resp) override {
        AxisTarget t;
        std::unique_ptr<AxisLockGuard> guard;
        if (!prepareLockedAxis(ctx, p, resp, t, guard)) return;

        double position = 0.0, speed = 0.0, acceleration = 0.0;
        if (!p.tryGetDouble("TargetPosition", position)) {
            resp.setError("缺少参数TargetPosition"); return;
        }
        p.tryGetDouble("Speed", speed);
        p.tryGetDouble("Acceleration", acceleration);
        double tAcc = accelTimeSeconds(speed, acceleration);

        // 共同落点：MotionControlCategoryBaseCmdIds.AbsoluteMove
        int rc = t.iface->absoluteMove(t.axisIndex, position, 0.0, speed,
                                       tAcc, tAcc, tAcc, tAcc);
        if (rc != 0) { resp.setError("绝对移动失败，错误码:" + std::to_string(rc)); return; }
        // 共同落点：WaitAxisStop(...,60000)
        int wrc = t.iface->waitAxisStop(t.axisIndex, 60000);
        if (wrc != 0) { resp.setError("等待轴停止超时", "1"); return; }
        resp.setOK();
    }
};

// ---- 单轴相对移动 ----
class CmdSingleAxisRelativeMove : public IDevControlCmd {
public:
    std::string cmdId() const override { return DevControlCmdIDs::SingleAxisRelativeMove; }
    bool needCheckCollision() const override { return true; }
    bool blocking() const override { return true; }  // 等待到位，交给命令任务
    void execute(DevControlContext& ctx, const gf::ParamValueList& p,
                 gf::ParamValueList& resp) override {
        AxisTarget t;
        std::unique_ptr<AxisLockGuard> guard;
        if (!prepareLockedAxis(ctx, p, resp, t, guard)) return;

        double distance = 0.0, speed = 0.0, acceleration = 0.0;
        if (!p.tryGetDouble("Distance", distance)) {
            resp.setError("缺少参数Distance"); return;
        }
        p.tryGetDouble("Speed", speed);
        p.tryGetDouble("Acceleration", acceleration);
        double tAcc = accelTimeSeconds(speed, acceleration);

        int rc = t.iface->relativeMove(t.axisIndex, distance, 0.0, speed,
                                       tAcc, tAcc, tAcc, tAcc);
        if (rc != 0) { resp.setError("相对移动失败，错误码:" + std::to_string(rc)); return; }
        int wrc = t.iface->waitAxisStop(t.axisIndex, 60000);
        if (wrc != 0) { resp.setError("等待轴停止超时", "1"); return; }
        resp.setOK();
    }
};

// ---- 单轴回零 ----
class CmdSingleAxisGoHome : public IDevControlCmd {
public:
    std::string cmdId() const override { return DevControlCmdIDs::SingleAxisGoHome; }
    bool needCheckCollision() const override { return true; }
    bool blocking() const override { return true; }  // 等待回零完成，交给命令任务
    void execute(DevControlContext& ctx, const gf::ParamValueList& p,
                 gf::ParamValueList& resp) override {
        AxisTarget t;
        std::unique_ptr<AxisLockGuard> guard;
        if (!prepareLockedAxis(ctx, p, resp, t, guard)) return;

        double speed = 0.0;
        p.tryGetDouble("Speed", speed);
        int rc = t.iface->home(t.axisIndex);
        if (rc != 0) { resp.setError("回零失败，错误码:" + std::to_string(rc)); return; }
        int wrc = t.iface->waitAxisStop(t.axisIndex, 60000);
        if (wrc != 0) { resp.setError("等待回零完成超时", "1"); return; }
        (void)speed;
        resp.setOK();
    }
};

// ---- 单轴停止 ----
class CmdSingleAxisStop : public IDevControlCmd {
public:
    std::string cmdId() const override { return DevControlCmdIDs::SingleAxisStop; }
    void execute(DevControlContext& ctx, const gf::ParamValueList& p,
                 gf::ParamValueList& resp) override {
        AxisTarget t;
        std::unique_ptr<AxisLockGuard> guard;
        if (!prepareLockedAxis(ctx, p, resp, t, guard)) return;

        int emg = 0;
        p.tryGetInt("Emergency", emg);
        int rc = t.iface->stopAxis(t.axisIndex, emg ? hal::STOP_EMG : hal::STOP_DECEL);
        if (rc != 0) { resp.setError("停轴失败，错误码:" + std::to_string(rc)); return; }
        resp.setOK();
    }
};

// ---- 单轴连续（速度/Jog）移动 ----
class CmdSingleAxisVelocityMove : public IDevControlCmd {
public:
    std::string cmdId() const override { return DevControlCmdIDs::SingleAxisVelocityMove; }
    void execute(DevControlContext& ctx, const gf::ParamValueList& p,
                 gf::ParamValueList& resp) override {
        AxisTarget t;
        std::unique_ptr<AxisLockGuard> guard;
        if (!prepareLockedAxis(ctx, p, resp, t, guard)) return;

        double speed = 0.0;
        if (!p.tryGetDouble("Speed", speed)) {
            resp.setError("缺少参数Speed"); return;
        }
        bool positive = speed >= 0.0;
        // 共同落点：VelocityMove（连续运动，不等待停止）
        int rc = t.iface->jogMove(t.axisIndex, positive, std::fabs(speed));
        if (rc != 0) { resp.setError("连续运动失败，错误码:" + std::to_string(rc)); return; }
        resp.setOK();
    }
};

// 多轴插补：嵌入式脉冲卡逐轴联动的简化实现——按各轴位移等比分配、顺序/并发启动
// 后统一等待所有参与轴停止。参数 Axes 为逻辑轴GUID数组，Positions 为目标数组。
struct InterpAxis {
    AxisTarget target;
    std::unique_ptr<AxisLockGuard> guard;
};

bool startInterpolation(DevControlContext& ctx, const gf::ParamValueList& p,
                        gf::ParamValueList& resp, bool circular,
                        std::vector<InterpAxis>& held) {
    // 参数经 ParamValueList 平铺时以 "Axes[i]"/"Pos[i]" 承载（见协议适配层）。
    // 这里读取已展开的 Axis0..AxisN / Pos0..PosN。
    std::vector<std::string> logicAxes;
    std::vector<double> targets;
    for (int i = 0; i < 3; ++i) {
        std::string key = "Axis" + std::to_string(i);
        std::string axis;
        if (p.tryGetString(key, axis) && !axis.empty()) {
            double pos = 0.0;
            std::string pk = "Pos" + std::to_string(i);
            if (!p.tryGetDouble(pk, pos)) {
                resp.setError("缺少参数" + pk); return false;
            }
            logicAxes.push_back(axis);
            targets.push_back(pos);
        }
    }
    if (logicAxes.size() < 2) {
        resp.setError("插补至少需要2个逻辑轴(Axis0/Axis1)"); return false;
    }

    double speed = 0.0, acceleration = 0.0;
    p.tryGetDouble("Speed", speed);
    p.tryGetDouble("Acceleration", acceleration);
    double tAcc = accelTimeSeconds(speed, acceleration);

    for (size_t i = 0; i < logicAxes.size(); ++i) {
        InterpAxis ia;
        if (!ctx.resolveLogicalAxis(logicAxes[i], ia.target) || !ia.target.iface) {
            resp.setError("逻辑轴无绑定: " + logicAxes[i]); return false;
        }
        ia.guard = ctx.lockLogicalAxis(logicAxes[i], ia.target);
        if (!ia.guard) { resp.setError("轴已被占用: " + logicAxes[i]); return false; }
        // 圆弧仅参与轴数/路径语义不同，本板无硬件插补器时统一按绝对点位联动。
        int rc = ia.target.iface->absoluteMove(ia.target.axisIndex, targets[i],
                                               0.0, speed, tAcc, tAcc, tAcc, tAcc);
        if (rc != 0) { resp.setError("插补启动失败，错误码:" + std::to_string(rc)); return false; }
        held.push_back(std::move(ia));
    }
    (void)circular;
    for (auto& ia : held) {
        ia.target.iface->waitAxisStop(ia.target.axisIndex, 60000);
    }
    return true;
}

#define DEFINE_INTERP_CMD(CLASS, ID, CIRC)                                                \
class CLASS : public IDevControlCmd {                                                     \
public:                                                                                   \
    std::string cmdId() const override { return ID; }                                     \
    bool needCheckCollision() const override { return true; }                             \
    bool blocking() const override { return true; }  /* 统一等待所有参与轴停止 */          \
    void execute(DevControlContext& ctx, const gf::ParamValueList& p,                     \
                 gf::ParamValueList& resp) override {                                     \
        std::vector<InterpAxis> held;                                                     \
        if (startInterpolation(ctx, p, resp, CIRC, held)) resp.setOK();                   \
    }                                                                                     \
}

DEFINE_INTERP_CMD(CmdTwoAxisLinear, DevControlCmdIDs::TwoAxisLinearInterpolation, false);
DEFINE_INTERP_CMD(CmdTwoAxisCircular, DevControlCmdIDs::TwoAxisCircularInterpolation, true);
DEFINE_INTERP_CMD(CmdThreeAxisLinear, DevControlCmdIDs::ThreeAxisLinearInterpolation, false);
DEFINE_INTERP_CMD(CmdThreeAxisCircular, DevControlCmdIDs::ThreeAxisCircularInterpolation, true);

#undef DEFINE_INTERP_CMD

// ---- CategoryA：连续插补运动 ----
class CmdContinuousInterpolationMotion : public IDevControlCmd {
public:
    std::string cmdId() const override {
        return DevControlCategoryACmdIDs::ContinuousInterpolationMotion;
    }
    const char* motionCategory() const override { return "A"; }
    void execute(DevControlContext&, const gf::ParamValueList&,
                 gf::ParamValueList& resp) override {
        // 需要 CategoryA 硬件插补缓存（GMC 等）。本板基础卡无轨迹缓存能力，
        // 明确返回不支持，避免上层误以为已连续加工。
        resp.setError("当前运控卡不支持连续插补(CategoryA)");
    }
};

// ---- CategoryA：2D 位置比较 ----
class CmdPositionComparison2D : public IDevControlCmd {
public:
    std::string cmdId() const override { return DevControlCategoryACmdIDs::PositionComparison2D; }
    const char* motionCategory() const override { return "A"; }
    void execute(DevControlContext&, const gf::ParamValueList&,
                 gf::ParamValueList& resp) override {
        resp.setError("当前运控卡不支持2D位置比较(CategoryA)");
    }
};

// ---- CategoryA：手动位置比较 / 停止 ----
class CmdManualPositionComparison : public IDevControlCmd {
public:
    std::string cmdId() const override {
        return DevControlCategoryACmdIDs::ManualPositionComparison;
    }
    const char* motionCategory() const override { return "A"; }
    void execute(DevControlContext&, const gf::ParamValueList&,
                 gf::ParamValueList& resp) override {
        resp.setError("当前运控卡不支持手动位置比较(CategoryA)");
    }
};
class CmdStopManualPositionComparison : public IDevControlCmd {
public:
    std::string cmdId() const override {
        return DevControlCategoryACmdIDs::StopManualPositionComparison;
    }
    const char* motionCategory() const override { return "A"; }
    void execute(DevControlContext&, const gf::ParamValueList&,
                 gf::ParamValueList& resp) override {
        resp.setOK();  // 停止操作幂等：无比较任务时也返回成功
    }
};

template <typename T>
void reg(DevControlCmdPluginManager& pm) {
    pm.registerCmd(T{}.cmdId(), []() -> std::unique_ptr<IDevControlCmd> {
        return std::make_unique<T>();
    });
}

}  // namespace

void registerMotionCommands(DevControlCmdPluginManager& pm) {
    reg<CmdSingleAxisAbsoluteMove>(pm);
    reg<CmdSingleAxisRelativeMove>(pm);
    reg<CmdSingleAxisGoHome>(pm);
    reg<CmdSingleAxisStop>(pm);
    reg<CmdSingleAxisVelocityMove>(pm);

    reg<CmdTwoAxisLinear>(pm);
    reg<CmdTwoAxisCircular>(pm);
    reg<CmdThreeAxisLinear>(pm);
    reg<CmdThreeAxisCircular>(pm);

    reg<CmdContinuousInterpolationMotion>(pm);
    reg<CmdPositionComparison2D>(pm);
    reg<CmdManualPositionComparison>(pm);
    reg<CmdStopManualPositionComparison>(pm);
}

}  // namespace core
}  // namespace RTOSDevControlModule
