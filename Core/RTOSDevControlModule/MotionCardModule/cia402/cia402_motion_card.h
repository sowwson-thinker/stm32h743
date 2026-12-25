#pragma once

// ============================================================================
// CiA402 运控卡接口实现（hal::IMotionCardInterface 的一个实现类）
//
// 作用：把"运控卡接口"的 15 个虚函数翻译成 CiA402 对象字典的读写，
//       再经 IBusTransport 落到具体总线（EtherCAT / FMC 并口）。
//
// 装配期装配：项目配置（DeviceControlModule/config/project_wiring.hpp 接线表 + project_parts.hpp
// 编译开关）决定本类实例走哪条通信方式（EtherCAT / 并行总线 / 板级直连），以及从站号、
// 窗口参数与脉冲当量；总线传输对象由项目装配层注入。本类不关心"是谁选了这条总线"，
// 只负责把虚函数翻译成对象字典读写；命令层与电气层同样不感知总线。
//
// 单位约定：接口层用 user unit，对象字典用脉冲；换算系数 pulsePerUnit。
// 轴地址约定：对象索引 + axis * kAxisObjectStride，步长按驱动器手册可调。
// ============================================================================

#include <cmath>
#include <cstdint>
#include <memory>
#include <string>

#include "MotionCardModule/bus/bus_transport.h"
#include "MotionCardModule/interface/hardware_interface.h"
#include "CommonModule/os/os_time.h"

namespace RTOSDevControlModule {
namespace hal {

class Cia402MotionCard : public IMotionCardInterface {
public:
    /// 轴间对象偏移步长：默认 0x100，0x100 步长下 16 轴仍落在 0x6000~0x6FFF 内
    static constexpr uint32_t kAxisObjectStride = 0x100u;

    Cia402MotionCard(std::string guid, int axes, std::unique_ptr<IBusTransport> bus,
                     double pulsePerUnit = 1000.0)
        : guid_(std::move(guid)), n_(axes), bus_(std::move(bus)),
          ppu_(pulsePerUnit > 0.0 ? pulsePerUnit : 1000.0) {}

    std::string cardGuid() const override { return guid_; }
    int axisCount() const override { return n_; }

    /// 诊断用：当前接的是哪条总线
    const char* transportName() const { return bus_ ? bus_->busName() : "NONE"; }

    // ---- 上电 / 下电（控制字 0x6040）----
    int servoOn(int axis, bool on) override {
        if (!okAxis(axis)) return kErrAxis;
        return writeObj(axis, cia402::kControlWord,
                        on ? cia402::kCwEnableOperation : cia402::kCwSwitchOn);
    }
    int isServoOn(int axis, bool& on) override {
        if (!okAxis(axis)) return kErrAxis;
        int32_t sw = 0;
        int rc = readObj(axis, cia402::kStatusWord, sw);
        if (rc != 0) return rc;
        on = (sw & cia402::kSwOperationEnabled) != 0;
        return 0;
    }

    // ---- 定位：写模式 + 轮廓速度 + 目标位置，再置新设定点位 ----
    int absoluteMove(int axis, double pos, double, double maxSpeed,
                     double, double, double, double) override {
        return startProfileMove(axis, pos, maxSpeed, false);
    }
    int relativeMove(int axis, double dist, double, double maxSpeed,
                     double, double, double, double) override {
        return startProfileMove(axis, dist, maxSpeed, true);
    }

    // ---- 连续运动（速度模式 PV）----
    int jogMove(int axis, bool positive, double maxSpeed) override {
        if (!okAxis(axis)) return kErrAxis;
        int rc = writeObj(axis, cia402::kModesOfOp, cia402::kModeProfileVelocity);
        if (rc != 0) return rc;
        rc = writeObj(axis, cia402::kProfileVel,
                      toPulses(positive ? maxSpeed : -maxSpeed));
        if (rc != 0) return rc;
        return writeObj(axis, cia402::kControlWord, cia402::kCwEnableOperation);
    }

    // ---- 停轴：急停走快速停机位，减速停保持使能并撤销新设定点 ----
    int stopAxis(int axis, StopType how) override {
        if (!okAxis(axis)) return kErrAxis;
        int32_t cw = (how == STOP_EMG) ? cia402::kCwQuickStop : cia402::kCwEnableOperation;
        return writeObj(axis, cia402::kControlWord, cw);
    }

    /// 等待轴停：轮询状态字"目标到达"位，超时返回 -22。
    /// 命令路径上会阻塞最长 timeoutMs，真机建议由独立总线周期任务维护过程映像。
    int waitAxisStop(int axis, int timeoutMs) override {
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
    int isAxisStopped(int axis, bool& stopped) override {
        if (!okAxis(axis)) return kErrAxis;
        int32_t sw = 0;
        int rc = readObj(axis, cia402::kStatusWord, sw);
        if (rc != 0) return rc;
        stopped = (sw & cia402::kSwTargetReached) != 0;
        return 0;
    }

    // ---- 报警复位 / 回零 ----
    int clearAlarm(int axis) override {
        if (!okAxis(axis)) return kErrAxis;
        int rc = writeObj(axis, cia402::kControlWord, cia402::kCwFaultReset);
        if (rc != 0) return rc;
        return writeObj(axis, cia402::kControlWord, cia402::kCwEnableOperation);
    }
    int home(int axis) override {
        if (!okAxis(axis)) return kErrAxis;
        int rc = writeObj(axis, cia402::kModesOfOp, cia402::kModeHoming);
        if (rc != 0) return rc;
        return writeObj(axis, cia402::kControlWord,
                        cia402::kCwEnableOperation | cia402::kCwNewSetPoint);
    }

    // ---- 位置（脉冲 <-> user unit）----
    int getPosition(int axis, double& pos) override {
        if (!okAxis(axis)) return kErrAxis;
        int32_t pulses = 0;
        int rc = readObj(axis, cia402::kPositionAct, pulses);
        if (rc != 0) return rc;
        pos = toUnits(pulses);
        return 0;
    }
    int setPosition(int axis, double pos) override {
        if (!okAxis(axis)) return kErrAxis;
        return writeObj(axis, cia402::kPositionAct, toPulses(pos));
    }

    /// 五态位：从状态字映射到 AxisStateBit
    int getStateBits(int axis, uint8_t& bits) override {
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

private:
    int startProfileMove(int axis, double value, double maxSpeed, bool relative) {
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
        // 加减速时间暂不下发，真机由卡侧参数表配置；此处只置新设定点启动定位
        return writeObj(axis, cia402::kControlWord,
                        cia402::kCwEnableOperation | cia402::kCwNewSetPoint);
    }

    bool okAxis(int axis) const { return axis >= 0 && axis < n_; }
    bool busReady() const { return bus_ != nullptr && bus_->ready(); }

    /// 轴对象索引：把轴号并入对象索引（每轴占 kAxisObjectStride 个对象槽）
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

    static constexpr int kErrAxis    = -21;  // 轴号越界（与接口层错误码一致）
    static constexpr int kErrTimeout = -22;  // 等待超时

    std::string guid_;
    int n_;
    std::unique_ptr<IBusTransport> bus_;
    double ppu_;
};

}  // namespace hal
}  // namespace RTOSDevControlModule
