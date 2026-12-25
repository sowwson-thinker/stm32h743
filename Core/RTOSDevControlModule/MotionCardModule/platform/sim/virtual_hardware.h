#pragma once

// ============================================================================
// 主机端仿真硬件平台：虚拟运控卡 + 虚拟 IO 设备 + 虚拟视觉。
// 行为与真机 Stm32 实现对齐，但不依赖任何 STM32/HAL 头文件，用于 PC 端测试。
// ============================================================================
#include <chrono>
#include <cmath>
#include <cstdint>
#include <map>
#include <string>
#include <thread>
#include <vector>

#include "MotionCardModule/interface/hardware_interface.h"

namespace RTOSDevControlModule {
namespace host {

class VirtualMotionCard : public hal::IMotionCardInterface {
public:
    VirtualMotionCard(std::string guid, int axes)
        : guid_(std::move(guid)), n_(axes) {
        pos_.assign(axes, 0.0);
        target_.assign(axes, 0.0);
        en_.assign(axes, false);
        alarm_.assign(axes, false);
        moving_.assign(axes, false);
        limit_.assign(axes, uint8_t(0));
    }

    std::string cardGuid() const override { return guid_; }
    int axisCount() const override { return n_; }

    int servoOn(int a, bool on) override {
        if (!okAxis(a)) return -21;
        en_[a] = on;
        if (on) limit_[a] |= hal::AXIS_ENABLED; else limit_[a] &= ~hal::AXIS_ENABLED;
        return 0;
    }
    int isServoOn(int a, bool& on) override { if (!okAxis(a)) return -21; on = en_[a]; return 0; }

    int absoluteMove(int a, double pos, double, double, double, double, double, double) override {
        if (!okAxis(a)) return -21;
        target_[a] = pos; moving_[a] = true;
        // 仿真立即到位（测试确定性）
        pos_[a] = pos; moving_[a] = false;
        return 0;
    }
    int relativeMove(int a, double d, double, double, double, double, double, double) override {
        if (!okAxis(a)) return -21;
        pos_[a] += d; moving_[a] = false;
        return 0;
    }
    int jogMove(int a, bool posDir, double) override {
        if (!okAxis(a)) return -21;
        pos_[a] += posDir ? 1.0 : -1.0;
        return 0;
    }
    int stopAxis(int a, hal::StopType) override { if (!okAxis(a)) return -21; moving_[a] = false; return 0; }
    int waitAxisStop(int a, int) override { if (!okAxis(a)) return -21; moving_[a] = false; return 0; }
    int isAxisStopped(int a, bool& s) override { if (!okAxis(a)) return -21; s = !moving_[a]; return 0; }
    int clearAlarm(int a) override { if (!okAxis(a)) return -21; alarm_[a] = false; limit_[a] &= ~hal::AXIS_ALARM; return 0; }
    int home(int a) override { if (!okAxis(a)) return -21; pos_[a] = 0.0; return 0; }

    int getPosition(int a, double& v) override { if (!okAxis(a)) return -21; v = pos_[a]; return 0; }
    int setPosition(int a, double v) override { if (!okAxis(a)) return -21; pos_[a] = v; return 0; }
    int getStateBits(int a, uint8_t& b) override { if (!okAxis(a)) return -21; b = limit_[a]; return 0; }

    // 测试辅助：设置某轴状态位（模拟限位/原点/报警）
    void setStateBit(int a, uint8_t bit, bool on) {
        if (!okAxis(a)) return;
        if (on) limit_[a] |= bit; else limit_[a] &= ~bit;
        if (bit == hal::AXIS_ALARM) alarm_[a] = on;
    }

private:
    bool okAxis(int a) const { return a >= 0 && a < n_; }
    std::string guid_;
    int n_;
    std::vector<double> pos_, target_;
    std::vector<bool> en_, alarm_, moving_;
    std::vector<uint8_t> limit_;
};

class VirtualDevice : public hal::IDeviceInterface {
public:
    explicit VirtualDevice(std::string guid) : guid_(std::move(guid)) {
        channels_ = {
            hal::IoChannelInfo{"IO-OUT-0", 0, false, false},
            hal::IoChannelInfo{"IO-OUT-1", 1, false, false},
            hal::IoChannelInfo{"IO-IN-0",  0, true,  false},
            hal::IoChannelInfo{"IO-IN-1",  1, true,  false},
            hal::IoChannelInfo{"IO-AIN-0", 0, true,  true},
        };
        dout_.assign(2, false);
        din_.assign(2, false);
        din_[0] = false; din_[1] = true;
        ain_.push_back(1.25);
    }

    std::string deviceGuid() const override { return guid_; }
    std::vector<hal::IoChannelInfo> ioChannels() const override { return channels_; }

    int readDigital(int ch, bool in, bool& v) override {
        if (in) { if (ch < 0 || ch >= 2) return -31; v = din_[ch]; }
        else    { if (ch < 0 || ch >= 2) return -31; v = dout_[ch]; }
        return 0;
    }
    int writeDigital(int ch, bool on) override {
        if (ch < 0 || ch >= 2) return -31;
        dout_[ch] = on;
        return 0;
    }
    int readAnalog(int ch, bool, double& v) override {
        if (ch != 0) return -32;
        v = ain_[0];
        return 0;
    }
    int writeAnalog(int ch, double v) override {
        if (ch != 0) return -32;
        ain_[0] = v;
        return 0;
    }
    int setChannelEnabled(int, bool, bool) override { return 0; }

private:
    std::string guid_;
    std::vector<hal::IoChannelInfo> channels_;
    std::vector<bool> dout_, din_;
    std::vector<double> ain_;
};

class VirtualVision : public hal::IVisionInterface {
public:
    std::string visionGuid() const override { return "VISION-VIRTUAL"; }
    int analyze(const std::string& model, hal::VisionResult& out) override {
        out.ok = true;
        out.model = model;
        out.offsetX = 0.01;
        out.offsetY = -0.02;
        out.angle = 0.0;
        out.message = "virtual vision";
        return 0;
    }
};

// 构建一个注册好全部虚拟硬件的平台
inline std::shared_ptr<hal::HardwarePlatform> makeVirtualHardwarePlatform();

}  // namespace host
}  // namespace RTOSDevControlModule
