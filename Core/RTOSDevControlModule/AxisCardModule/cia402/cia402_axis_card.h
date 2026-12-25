#pragma once

// ============================================================================
// CiA402 运控卡实现（hal::IAxisControl 的一个实现类）
//
// 对应关系：G5 的 MotionControlBase + MotionControlLeadshine 等具体卡实现。
//   本类把"卡驱动命令总线"（AxisControlCategoryBaseCmdIds）翻译成 CiA402
//   对象字典的读写，再经 IBusTransport 落到具体总线（EtherCAT / FMC 并口）。
//
// 装配期装配：项目配置（DeviceControlModule/config/project_wiring.hpp 接线表 +
// project_parts.hpp 编译开关）决定本类实例走哪条通信方式（EtherCAT / 并行总线 /
// 板级直连），以及从站号、窗口参数与脉冲当量；总线传输对象由项目装配层注入。
// 本类不关心"是谁选了这条总线"，只负责把命令翻译成对象字典读写。
//
// 单位约定：接口层 user unit，对象字典脉冲；换算系数 pulsePerUnit。
// 轴地址约定：对象索引 + axis * kAxisObjectStride，步长按驱动器手册可调。
// ============================================================================

#include <cmath>
#include <cstdint>
#include <cstdlib>
#include <map>
#include <memory>
#include <string>

#include "AxisCardModule/bus/bus_transport.h"
#include "AxisCardModule/interface/axis_card_cmd.h"
#include "AxisCardModule/interface/hardware_interface.h"
#include "CommonModule/os/os_time.h"

namespace RTOSDevControlModule {
namespace hal {

class Cia402AxisControl : public IAxisControl {
public:
    /// 轴间对象偏移步长：默认 0x100，0x100 步长下 16 轴仍落在 0x6000~0x6FFF 内
    static constexpr uint32_t kAxisObjectStride = 0x100u;

    Cia402AxisControl(std::string guid, int axes, std::unique_ptr<IBusTransport> bus,
                      double pulsePerUnit = 1000.0)
        : guid_(std::move(guid)), n_(axes), bus_(std::move(bus)),
          ppu_(pulsePerUnit > 0.0 ? pulsePerUnit : 1000.0) {}

    std::string cardGuid() const override { return guid_; }
    int supportAxisNum() const override { return n_; }

    /// 诊断用：当前接的是哪条总线
    const char* transportName() const { return bus_ ? bus_->busName() : "NONE"; }

    // ---- 对应 IMotionControl.IniMotionCard / CloseMotionCard / SetAxisCfgInfo / GetCardSoftVersion ----
    int iniAxisCard(int cardNo, const std::string& cardInfo) override {
        (void)cardInfo;
        return (cardNo >= 0) ? 0 : kErrCard;
    }
    int closeAxisCard(int) override { return 0; }
    int setAxisCfgInfo(int, const std::string&) override { return 0; }
    int getCardSoftVersion(int& version) override {
        version = 1;
        return 0;
    }

    /// 绑定"轴 GUID/别名 -> 物理轴号"（对应 G5 IniMotionCard 建立的轴表）。
    void bindAxisGuid(int axis, const std::string& guid) override {
        if (!guid.empty()) axisByGuid_[guid] = axis;
    }

    // ---- 对应 IMotionControl.ExecCmd：命令总线式下发 ----
    std::unique_ptr<AxisControl_Cmd_Response_Base>
    execCmd(const std::string& cmdId, const AxisControl_Cmd_Param_Base& param) override {
        if (param.bindFailed()) return fail(param.bindError, kErrBadParam);

        if (cmdId == AxisControlCategoryBaseCmdIds::IniAxisCard) {
            const auto& p = static_cast<const IniAxisCardCommandParam&>(param);
            return result(iniAxisCard(p.cardNo, p.cfgInfo));
        }
        if (cmdId == AxisControlCategoryBaseCmdIds::CloseAxisCard) {
            const auto& p = static_cast<const CloseAxisCardCommandParam&>(param);
            return result(closeAxisCard(p.cardNo));
        }
        if (cmdId == AxisControlCategoryBaseCmdIds::GetCardSoftVersion) {
            int ver = 0;
            int rc = getCardSoftVersion(ver);
            auto r = makeR<GetCardSoftVersionCommandResponse>();
            r->result = rc;
            static_cast<GetCardSoftVersionCommandResponse*>(r.get())->version = ver;
            return r;
        }
        if (cmdId == AxisControlCategoryBaseCmdIds::AbsoluteMove) {
            const auto& p = static_cast<const AbsoluteMoveCommandParam&>(param);
            return result(moveProfile(axisOf(p.guid), p.pos, p.maxSpeed, /*relative=*/false));
        }
        if (cmdId == AxisControlCategoryBaseCmdIds::RelativeMove) {
            const auto& p = static_cast<const RelativeMoveCommandParam&>(param);
            return result(moveProfile(axisOf(p.guid), p.pos, p.maxSpeed, /*relative=*/true));
        }
        if (cmdId == AxisControlCategoryBaseCmdIds::VelocityMove) {
            const auto& p = static_cast<const VelocityMoveCommandParam&>(param);
            return result(jogVelocity(axisOf(p.guid), p.maxSpeed >= 0.0, std::fabs(p.maxSpeed)));
        }
        if (cmdId == AxisControlCategoryBaseCmdIds::AxisStop) {
            const auto& p = static_cast<const AxisStopCommandParam&>(param);
            return result(stopAxis(axisOf(p.guid), p.stopType == 1 ? STOP_EMG : STOP_DECEL));
        }
        if (cmdId == AxisControlCategoryBaseCmdIds::WaitAxisStop) {
            const auto& p = static_cast<const WaitAxisStopCommandParam&>(param);
            return result(waitStop(axisOf(p.guid), p.timeOut));
        }
        if (cmdId == AxisControlCategoryBaseCmdIds::AxisHome) {
            const auto& p = static_cast<const AxisHomeCommandParam&>(param);
            return result(homeAxis(axisOf(p.guid)));
        }
        if (cmdId == AxisControlCategoryBaseCmdIds::AxisEnabled) {
            const auto& p = static_cast<const AxisEnabledCommandParam&>(param);
            return result(servoOn(axisOf(p.guid), p.enabled));
        }
        if (cmdId == AxisControlCategoryBaseCmdIds::ClearAxisAlarm) {
            const auto& p = static_cast<const ClearAxisAlarmCommandParam&>(param);
            return result(clearAlarm(axisOf(p.guid)));
        }
        if (cmdId == AxisControlCategoryBaseCmdIds::GetAxisPos) {
            const auto& p = static_cast<const GetAxisPosByGuidCommandParam&>(param);
            double pos = 0.0;
            int rc = getPos(axisOf(p.guid), pos);
            auto r = makeR<GetAxisPosCommandResponse>();
            r->result = rc;
            static_cast<GetAxisPosCommandResponse*>(r.get())->axisPos = pos;
            return r;
        }
        if (cmdId == AxisControlCategoryBaseCmdIds::SetAxisPos) {
            const auto& p = static_cast<const SetAxisPosCommandParam&>(param);
            return result(setPos(p.axis, p.axisPos));
        }
        if (cmdId == AxisControlCategoryBaseCmdIds::GetAxisState) {
            const auto& p = static_cast<const GetAxisStateByGuidCommandParam&>(param);
            uint8_t bits = 0;
            int rc = getStateBits(axisOf(p.guid), bits);
            auto r = makeR<GetAxisStateCommandResponse>();
            r->result = rc;
            static_cast<GetAxisStateCommandResponse*>(r.get())->state = bits;
            return r;
        }
        // 多轴插补 / 卡上 IO / A 类在线改参：CiA402 单卡实现不具备，交回不支持。
        if (cmdId == AxisControlCategoryBaseCmdIds::TwoAxisLinearInterpolation ||
            cmdId == AxisControlCategoryBaseCmdIds::ThreeAxisLinearInterpolation ||
            cmdId == AxisControlCategoryBaseCmdIds::TwoAxisCircularInterpolation ||
            cmdId == AxisControlCategoryBaseCmdIds::ThreeAxisCircularInterpolation) {
            return fail("interpolation is not supported by cia402 card", kErrUnsupported);
        }
        return fail("unsupported cmd: " + cmdId, kErrUnsupported);
    }

private:
    // ---- 与 IMotionControl 动作语义等价的私有实现 ----

    int servoOn(int axis, bool on) {
        if (!okAxis(axis)) return kErrAxis;
        return writeObj(axis, cia402::kControlWord,
                        on ? cia402::kCwEnableOperation : cia402::kCwSwitchOn);
    }

    int moveProfile(int axis, double value, double maxSpeed, bool relative) {
        if (!okAxis(axis)) return kErrAxis;
        if (!busReady()) return kErrBusNotReady;
        int32_t pulses = 0;
        if (relative) {
            int32_t cur = 0;
            int rc = readObj(axis, cia402::kPositionAct, cur);
            if (rc != 0) return rc;
            pulses = cur + toPulses(value);
        } else {
            pulses = toPulses(value);
        }
        int rc = writeObj(axis, cia402::kModesOfOp, cia402::kModeProfilePosition);
        if (rc != 0) return rc;
        rc = writeObj(axis, cia402::kProfileVel, toPulses(maxSpeed));
        if (rc != 0) return rc;
        rc = writeObj(axis, cia402::kPositionTar, pulses);
        if (rc != 0) return rc;
        return writeObj(axis, cia402::kControlWord,
                        cia402::kCwEnableOperation | cia402::kCwNewSetPoint);
    }

    int jogVelocity(int axis, bool positive, double maxSpeed) {
        if (!okAxis(axis)) return kErrAxis;
        int rc = writeObj(axis, cia402::kModesOfOp, cia402::kModeProfileVelocity);
        if (rc != 0) return rc;
        rc = writeObj(axis, cia402::kProfileVel, toPulses(positive ? maxSpeed : -maxSpeed));
        if (rc != 0) return rc;
        return writeObj(axis, cia402::kControlWord, cia402::kCwEnableOperation);
    }

    int stopAxis(int axis, StopType how) {
        if (!okAxis(axis)) return kErrAxis;
        int32_t cw = (how == STOP_EMG) ? cia402::kCwQuickStop : cia402::kCwEnableOperation;
        return writeObj(axis, cia402::kControlWord, cw);
    }

    int waitStop(int axis, int timeoutMs) {
        if (!okAxis(axis)) return kErrAxis;
        if (!busReady()) return kErrBusNotReady;
        for (int waited = 0;; ++waited) {
            int32_t sw = 0;
            int rc = readObj(axis, cia402::kStatusWord, sw);
            if (rc != 0) return rc;
            if ((sw & cia402::kSwTargetReached) != 0) return 0;
            if (timeoutMs <= 0 || waited >= timeoutMs) return kErrTimeout;
            os::sleepMs(1);
        }
    }

    int clearAlarm(int axis) {
        if (!okAxis(axis)) return kErrAxis;
        int rc = writeObj(axis, cia402::kControlWord, cia402::kCwFaultReset);
        if (rc != 0) return rc;
        return writeObj(axis, cia402::kControlWord, cia402::kCwEnableOperation);
    }

    int homeAxis(int axis) {
        if (!okAxis(axis)) return kErrAxis;
        int rc = writeObj(axis, cia402::kModesOfOp, cia402::kModeHoming);
        if (rc != 0) return rc;
        return writeObj(axis, cia402::kControlWord,
                        cia402::kCwEnableOperation | cia402::kCwNewSetPoint);
    }

    int getPos(int axis, double& pos) {
        if (!okAxis(axis)) return kErrAxis;
        int32_t pulses = 0;
        int rc = readObj(axis, cia402::kPositionAct, pulses);
        if (rc != 0) return rc;
        pos = toUnits(pulses);
        return 0;
    }

    int setPos(int axis, double pos) {
        if (!okAxis(axis)) return kErrAxis;
        return writeObj(axis, cia402::kPositionAct, toPulses(pos));
    }

    /// 五态位：从状态字映射到 AxisStateBit
    int getStateBits(int axis, uint8_t& bits) {
        if (!okAxis(axis)) return kErrAxis;
        int32_t sw = 0;
        int rc = readObj(axis, cia402::kStatusWord, sw);
        if (rc != 0) return rc;
        uint8_t b = 0;
        if ((sw & cia402::kSwPositiveLimit) != 0) b |= AXIS_POS_LIMIT;
        if ((sw & cia402::kSwHomeSignal) != 0)    b |= AXIS_HOME;
        if ((sw & cia402::kSwNegativeLimit) != 0) b |= AXIS_NEG_LIMIT;
        if ((sw & cia402::kSwFault) != 0)         b |= AXIS_ALARM;
        if ((sw & cia402::kSwOperationEnabled) != 0) b |= AXIS_ENABLED;
        bits = b;
        return 0;
    }

    // ---- 小工具 ----

    /// 轴 GUID -> 物理轴号（对应 G5 MotionControlBase.GetAxisByGuid）。
    /// 未登记的 GUID：若为纯数字串按轴号理解，否则返回 -1 交动作方法统一判越界。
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

    bool okAxis(int axis) const { return axis >= 0 && axis < n_; }
    bool busReady() const { return bus_ != nullptr && bus_->ready(); }

    static uint32_t axisIndex(uint32_t index, int axis) {
        return index + uint32_t(axis) * kAxisObjectStride;
    }

    int writeObj(int axis, uint32_t index, int32_t value) {
        if (!busReady()) return kErrBusNotReady;
        return bus_->writeObject(axisIndex(index, axis), 0, value);
    }
    int readObj(int axis, uint32_t index, int32_t& value) {
        if (!busReady()) return kErrBusNotReady;
        return bus_->readObject(axisIndex(index, axis), 0, value);
    }

    int32_t toPulses(double v) const { return int32_t(std::llround(v * ppu_)); }
    double toUnits(int32_t pulses) const { return double(pulses) / ppu_; }

    template <typename R>
    static std::unique_ptr<AxisControl_Cmd_Response_Base> makeR() {
        return std::unique_ptr<AxisControl_Cmd_Response_Base>(new R());
    }
    static std::unique_ptr<AxisControl_Cmd_Response_Base> result(int rc) {
        auto r = std::unique_ptr<AxisControl_Cmd_Response_Base>(new AxisControl_Cmd_Response_Base());
        r->result = rc;
        return r;
    }
    static std::unique_ptr<AxisControl_Cmd_Response_Base> fail(const std::string& msg, int code) {
        auto r = std::unique_ptr<AxisControl_Cmd_Response_Base>(new AxisControl_Cmd_Response_Base());
        r->result = code;
        r->errorMsg = msg;
        return r;
    }

    static constexpr int kErrAxis        = -21;  // 轴号越界
    static constexpr int kErrTimeout     = -22;  // 等待超时
    static constexpr int kErrCard        = -23;  // 卡号非法
    static constexpr int kErrBusNotReady = -24;  // 总线未就绪
    static constexpr int kErrBadParam    = -25;  // 卡驱动参数绑定失败
    static constexpr int kErrUnsupported = -26;  // 该卡不支持此命令

    std::string guid_;
    int n_;
    std::unique_ptr<IBusTransport> bus_;
    double ppu_;
    std::map<std::string, int> axisByGuid_;  // 轴 GUID/别名 -> 物理轴号
};

}  // namespace hal
}  // namespace RTOSDevControlModule
