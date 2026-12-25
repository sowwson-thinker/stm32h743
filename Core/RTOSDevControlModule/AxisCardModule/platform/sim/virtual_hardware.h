#pragma once

// ============================================================================
// 主机端仿真硬件平台：虚拟运控卡 + 虚拟 IO 设备 + 虚拟视觉。
// 行为与真机 Stm32 实现对齐，但不依赖任何 STM32/HAL 头文件，用于 PC 端测试。
//
// 类名与接口名对齐 Griffins.ImeIOT.Generic：
//   VirtualAxisControl    <- IMotionControl（成员收敛为 execCmd 命令总线）
//   VirtualAnalogStateIO  <- IAnalogStateIOBase（+ IGenericDevicePlugin 的 Name/Init）
//   VirtualVisionDriver   <- IVisionDriver
// ============================================================================
#include <chrono>
#include <cmath>
#include <cstdint>
#include <cstdlib>
#include <map>
#include <memory>
#include <string>
#include <thread>
#include <vector>

#include "AxisCardModule/interface/axis_card_cmd.h"
#include "AxisCardModule/interface/hardware_interface.h"
#include "AxisCardModule/interface/hardware_platform.h"

namespace RTOSDevControlModule {
namespace host {

class VirtualAxisControl : public hal::IAxisControl {
public:
    VirtualAxisControl(std::string guid, int axes)
        : guid_(std::move(guid)), n_(axes) {
        const size_t k = static_cast<size_t>(axes > 0 ? axes : 0);
        pos_.assign(k, 0.0);
        en_.assign(k, false);
        alarm_.assign(k, false);
        moving_.assign(k, false);
        limit_.assign(k, uint8_t(0));
    }

    std::string cardGuid() const override { return guid_; }
    int supportAxisNum() const override { return n_; }

    // ---- 对应 IMotionControl.IniMotionCard / CloseMotionCard / SetAxisCfgInfo / GetCardSoftVersion ----
    int iniAxisCard(int, const std::string&) override { return 0; }
    int closeAxisCard(int) override { return 0; }
    int setAxisCfgInfo(int, const std::string&) override { return 0; }
    int getCardSoftVersion(int& version) override { version = 1; return 0; }

    /// 绑定"轴 GUID -> 物理轴号"（对应 G5 MotionControlBase 的轴表）。
    void bindAxisGuid(int axis, const std::string& guid) override {
        if (!guid.empty()) axisByGuid_[guid] = axis;
    }

    // ---- 对应 IMotionControl.ExecCmd ----
    std::unique_ptr<hal::AxisControl_Cmd_Response_Base>
    execCmd(const std::string& cmdId, const hal::AxisControl_Cmd_Param_Base& param) override {
        if (param.bindFailed()) return fail(param.bindError);

        if (cmdId == hal::AxisControlCategoryBaseCmdIds::AbsoluteMove) {
            const auto& p = static_cast<const hal::AbsoluteMoveCommandParam&>(param);
            int a = axisOf(p.guid);
            if (!okAxis(a)) return fail("axis not found");
            pos_[a] = p.pos;
            moving_[a] = false;          // 仿真立即到位（测试确定性）
            return ok();
        }
        if (cmdId == hal::AxisControlCategoryBaseCmdIds::RelativeMove) {
            const auto& p = static_cast<const hal::RelativeMoveCommandParam&>(param);
            int a = axisOf(p.guid);
            if (!okAxis(a)) return fail("axis not found");
            pos_[a] += p.pos;
            moving_[a] = false;
            return ok();
        }
        if (cmdId == hal::AxisControlCategoryBaseCmdIds::VelocityMove) {
            const auto& p = static_cast<const hal::VelocityMoveCommandParam&>(param);
            int a = axisOf(p.guid);
            if (!okAxis(a)) return fail("axis not found");
            pos_[a] += (p.maxSpeed >= 0.0) ? 1.0 : -1.0;
            return ok();
        }
        if (cmdId == hal::AxisControlCategoryBaseCmdIds::AxisStop) {
            const auto& p = static_cast<const hal::AxisStopCommandParam&>(param);
            int a = axisOf(p.guid);
            if (!okAxis(a)) return fail("axis not found");
            moving_[a] = false;
            return ok();
        }
        if (cmdId == hal::AxisControlCategoryBaseCmdIds::WaitAxisStop) {
            const auto& p = static_cast<const hal::WaitAxisStopCommandParam&>(param);
            int a = axisOf(p.guid);
            if (!okAxis(a)) return fail("axis not found");
            moving_[a] = false;
            return ok();
        }
        if (cmdId == hal::AxisControlCategoryBaseCmdIds::AxisHome) {
            const auto& p = static_cast<const hal::AxisHomeCommandParam&>(param);
            int a = axisOf(p.guid);
            if (!okAxis(a)) return fail("axis not found");
            pos_[a] = 0.0;
            return ok();
        }
        if (cmdId == hal::AxisControlCategoryBaseCmdIds::AxisEnabled) {
            const auto& p = static_cast<const hal::AxisEnabledCommandParam&>(param);
            int a = axisOf(p.guid);
            if (!okAxis(a)) return fail("axis not found");
            en_[a] = p.enabled;
            if (p.enabled) limit_[a] = static_cast<uint8_t>(limit_[a] | hal::AXIS_ENABLED);
            else           limit_[a] = static_cast<uint8_t>(limit_[a] & ~hal::AXIS_ENABLED);
            return ok();
        }
        if (cmdId == hal::AxisControlCategoryBaseCmdIds::ClearAxisAlarm) {
            const auto& p = static_cast<const hal::ClearAxisAlarmCommandParam&>(param);
            int a = axisOf(p.guid);
            if (!okAxis(a)) return fail("axis not found");
            alarm_[a] = false;
            limit_[a] = static_cast<uint8_t>(limit_[a] & ~hal::AXIS_ALARM);
            return ok();
        }
        if (cmdId == hal::AxisControlCategoryBaseCmdIds::GetAxisPos) {
            const auto& p = static_cast<const hal::GetAxisPosByGuidCommandParam&>(param);
            int a = axisOf(p.guid);
            if (!okAxis(a)) return fail("axis not found");
            auto r = std::unique_ptr<hal::AxisControl_Cmd_Response_Base>(
                new hal::GetAxisPosCommandResponse());
            r->result = 0;
            static_cast<hal::GetAxisPosCommandResponse*>(r.get())->axisPos = pos_[a];
            return r;
        }
        if (cmdId == hal::AxisControlCategoryBaseCmdIds::SetAxisPos) {
            const auto& p = static_cast<const hal::SetAxisPosCommandParam&>(param);
            if (!okAxis(p.axis)) return fail("axis not found");
            pos_[p.axis] = p.axisPos;
            return ok();
        }
        if (cmdId == hal::AxisControlCategoryBaseCmdIds::GetAxisState) {
            const auto& p = static_cast<const hal::GetAxisStateByGuidCommandParam&>(param);
            int a = axisOf(p.guid);
            if (!okAxis(a)) return fail("axis not found");
            auto r = std::unique_ptr<hal::AxisControl_Cmd_Response_Base>(
                new hal::GetAxisStateCommandResponse());
            r->result = 0;
            static_cast<hal::GetAxisStateCommandResponse*>(r.get())->state = limit_[a];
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

    // 测试辅助：设置某轴状态位（模拟限位/原点/报警）
    void setStateBit(int a, uint8_t bit, bool on) {
        if (!okAxis(a)) return;
        if (on) limit_[a] = static_cast<uint8_t>(limit_[a] | bit); else limit_[a] = static_cast<uint8_t>(limit_[a] & ~bit);
        if (bit == hal::AXIS_ALARM) alarm_[a] = on;
    }

private:
    bool okAxis(int a) const { return a >= 0 && a < n_; }

    /// 轴 GUID -> 物理轴号；未登记的纯数字串按轴号理解。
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

    static std::unique_ptr<hal::AxisControl_Cmd_Response_Base> ok() {
        auto r = std::unique_ptr<hal::AxisControl_Cmd_Response_Base>(
            new hal::AxisControl_Cmd_Response_Base());
        r->result = 0;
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
    int n_;
    std::vector<double> pos_;
    std::vector<bool> en_, alarm_, moving_;
    std::vector<uint8_t> limit_;
    std::map<std::string, int> axisByGuid_;
};

class VirtualAnalogStateIO : public hal::IAnalogStateIOBase {
public:
    explicit VirtualAnalogStateIO(std::string guid) : guid_(std::move(guid)) {
        channels_ = {
            hal::IoChannelInfo{"IO-OUT-0", 0, false, false},
            hal::IoChannelInfo{"IO-OUT-1", 1, false, false},
            hal::IoChannelInfo{"IO-IN-0",  0, true,  false},
            hal::IoChannelInfo{"IO-IN-1",  1, true,  false},
            hal::IoChannelInfo{"IO-AIN-0", 0, true,  true},
        };
        dout_.assign(2, false);
        din_.assign(2, false);
        din_[0] = false;
        din_[1] = true;
        ain_.push_back(1.25);
    }

    std::string name() const override { return "virtual-io"; }
    std::string deviceGuid() const override { return guid_; }
    int init(const std::string&) override { return 0; }

    std::vector<hal::IoChannelInfo> stateChannelInfos() const override {
        std::vector<hal::IoChannelInfo> v;
        for (const auto& c : channels_) if (!c.isAnalog) v.push_back(c);
        return v;
    }
    std::vector<hal::IoChannelInfo> analogChannelInfos() const override {
        std::vector<hal::IoChannelInfo> v;
        for (const auto& c : channels_) if (c.isAnalog) v.push_back(c);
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

    // 对应 ReadState / WriteState（数字量）
    int readState(const std::string& guid, bool& v) override {
        hal::IoChannelInfo c;
        if (getStateChannelInfo(guid, c) != 0) return -31;
        v = c.isInput ? din_[static_cast<size_t>(c.channel)] : dout_[static_cast<size_t>(c.channel)];
        return 0;
    }
    int writeState(const std::string& guid, bool on) override {
        hal::IoChannelInfo c;
        if (getStateChannelInfo(guid, c) != 0) return -31;
        if (c.isInput) return -31;  // 输入点不可写
        dout_[static_cast<size_t>(c.channel)] = on;
        return 0;
    }
    // 对应 ReadAnlog / WriteAnlog（模拟量）
    int readAnlog(const std::string& guid, double& v) override {
        hal::IoChannelInfo c;
        if (getAnalogChannelInfo(guid, c) != 0) return -32;
        v = ain_[static_cast<size_t>(c.channel)];
        return 0;
    }
    int writeAnlog(const std::string& guid, double v) override {
        hal::IoChannelInfo c;
        if (getAnalogChannelInfo(guid, c) != 0) return -32;
        ain_[static_cast<size_t>(c.channel)] = v;
        return 0;
    }

private:
    std::string guid_;
    std::vector<hal::IoChannelInfo> channels_;
    std::vector<bool> dout_, din_;
    std::vector<double> ain_;
};

class VirtualVisionDriver : public hal::IVisionDriver {
public:
    explicit VirtualVisionDriver(std::string guid = "VISION-VIRTUAL")
        : guid_(std::move(guid)) {}

    std::string visionGuid() const override { return guid_; }
    int init(const std::string&) override { return 0; }

    // 对应 IVisionDriver.ExecCmd
    std::unique_ptr<hal::Vision_Cmd_Response_Base>
    execCmd(const std::string& cmdId, const hal::Vision_Cmd_Param_Base& param) override {
        auto r = std::unique_ptr<hal::Vision_Cmd_Response_Base>(new hal::Vision_Cmd_Response_Base());
        r->result = 0;
        r->ok = true;
        r->model = param.modelName.empty() ? cmdId : param.modelName;
        r->offsetX = 0.01;
        r->offsetY = -0.02;
        r->angle = 0.0;
        r->message = "virtual vision";
        return r;
    }

private:
    std::string guid_;
};

}  // namespace host
}  // namespace RTOSDevControlModule
