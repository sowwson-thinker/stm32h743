#pragma once

// ============================================================================
// 总线传输层（位于"运控卡接口实现"之下、"板级平台"之上）
//   IBusTransport      —— 总线读写原语：按对象字典 index/sub 读写一个量
//   EthercatTransport  —— EtherCAT（CiA402）：直接按对象索引寻址从站对象
//   FmcTransport       —— FMC 并行总线：对象索引先换算成寄存器窗口字节偏移
//
// 为什么单独一层：通信方式由项目配置（DeviceControlModule/config/project_parts.hpp）在装配期选定，
// 卡型决定"接口实现类"，通信方式决定"transport"。下面两个 transport 实现按编译开关
// 条件编译：本项目没用到的总线会被整体裁掉，根本不出现在编译产物里。
// IMotionCardInterface 的 15 个虚函数、命令层、电气层代码一律不感知总线。
//
// 约定：BusWriteFn / BusReadFn 的 addr 参数语义为"对象键" = (index << 16) | sub，
//   由各平台注入的底层函数自行解释：
//     * 真机 EtherCAT：交给 ESC / 过程映像层；
//     * 真机 FMC：换算成实际寄存器地址后读写内存映射窗口；
//     * PC 仿真：落到内存对象字典模型（见 port/posix/bus_hardware.h）。
//   FmcTransport 额外做一次"寄存器窗口内字节偏移"的范围校验，保证并口访问不越界。
//
// 本层不依赖任何 OS 与芯片头文件，主机与真机可共用。
// ============================================================================

#include <cstdint>
#include <functional>
#include <utility>

#include "DeviceControlModule/config/project_parts.hpp"

namespace RTOSDevControlModule {
namespace hal {

/// CiA402 常用对象（对象字典索引）与位定义（子集，够单轴定位/回零用）
namespace cia402 {

// ---- 对象 ----（子索引固定 0）
constexpr uint32_t kControlWord  = 0x6040;  // 控制字
constexpr uint32_t kStatusWord   = 0x6041;  // 状态字
constexpr uint32_t kModesOfOp    = 0x6060;  // 运行模式（写）
constexpr uint32_t kModesDisp    = 0x6061;  // 运行模式（读）
constexpr uint32_t kPositionAct  = 0x6064;  // 实际位置（脉冲）
constexpr uint32_t kPositionTar  = 0x607A;  // 目标位置（脉冲）
constexpr uint32_t kProfileVel   = 0x6081;  // 轮廓速度
constexpr uint32_t kProfileAccel = 0x6083;  // 轮廓加速度
constexpr uint32_t kProfileDecel = 0x6084;  // 轮廓减速度

// ---- 控制字位 ----（低 4 位是 CiA402 状态机命令）
constexpr int32_t kCwSwitchOn        = 0x0006;  // 上电
constexpr int32_t kCwEnableOperation = 0x000F;  // 使能运行
constexpr int32_t kCwQuickStop       = 0x0002;  // 快速停机
constexpr int32_t kCwNewSetPoint     = 0x0010;  // 新设定点（触发定位/回零）
constexpr int32_t kCwFaultReset      = 0x0080;  // 故障复位

// ---- 状态字位 ----
constexpr int32_t kSwOperationEnabled = 0x0004;  // 运行使能
constexpr int32_t kSwFault            = 0x0008;  // 故障
constexpr int32_t kSwTargetReached    = 0x0400;  // 目标到达（此处即"已停"）
constexpr int32_t kSwPositiveLimit    = 0x0800;  // 正限位
constexpr int32_t kSwNegativeLimit    = 0x1000;  // 负限位
constexpr int32_t kSwHomeSignal       = 0x2000;  // 原点信号

// ---- 运行模式 ----
constexpr int32_t kModeProfilePosition = 1;  // 轮廓位置模式 PP
constexpr int32_t kModeProfileVelocity = 3;  // 轮廓速度模式 PV
constexpr int32_t kModeHoming          = 6;  // 回零模式 HM

}  // namespace cia402

// 总线读写函数：addr = 对象键，v/value 为脉冲或模式等整型量
using BusWriteFn = std::function<int(uint32_t addr, int32_t value)>;
using BusReadFn  = std::function<int(uint32_t addr, int32_t& value)>;

/// 总线未就绪 / 地址超出可寻址范围（与接口层错误码语义一致）
constexpr int kErrBusNotReady = -43;
constexpr int kErrBusAddress  = -44;

/// 总线读写原语抽象。所有运控卡接口实现都只经本抽象访问硬件。
class IBusTransport {
public:
    virtual ~IBusTransport() = default;

    /// 总线名（"ETHERCAT" / "FMC"），用于诊断与日志
    virtual const char* busName() const = 0;
    /// 站号（EtherCAT 从站号 / FMC 窗口号）
    virtual int node() const = 0;
    /// 底层读写函数是否已注入且可用
    virtual bool ready() const = 0;

    /// 写一个对象：index 为对象字典索引，sub 为子索引，value 为整型量
    virtual int writeObject(uint32_t index, uint32_t sub, int32_t value) = 0;
    /// 读一个对象
    virtual int readObject(uint32_t index, uint32_t sub, int32_t& value) = 0;

protected:
    /// 对象键编码：(index << 16) | sub
    static uint32_t keyOf(uint32_t index, uint32_t sub) {
        return (index << 16) | (sub & 0xFFFFu);
    }
};

#if PROJECT_PART_ENABLE_BUS_ETHERCAT

/// EtherCAT 总线：从站过程映像按对象字典寻址，addr 即对象键。
class EthercatTransport : public IBusTransport {
public:
    EthercatTransport(int slaveIndex, BusWriteFn wr, BusReadFn rd)
        : slave_(slaveIndex), wr_(std::move(wr)), rd_(std::move(rd)) {}

    const char* busName() const override { return "ETHERCAT"; }
    int node() const override { return slave_; }
    bool ready() const override { return slave_ >= 0 && wr_ != nullptr && rd_ != nullptr; }

    int writeObject(uint32_t index, uint32_t sub, int32_t value) override {
        if (!ready()) return kErrBusNotReady;
        if (index > 0xFFFFu) return kErrBusAddress;  // 对象索引只有 16 位
        return wr_(keyOf(index, sub), value);
    }
    int readObject(uint32_t index, uint32_t sub, int32_t& value) override {
        if (!ready()) return kErrBusNotReady;
        if (index > 0xFFFFu) return kErrBusAddress;
        return rd_(keyOf(index, sub), value);
    }

private:
    int slave_;
    BusWriteFn wr_;
    BusReadFn rd_;
};
#endif  // PROJECT_PART_ENABLE_BUS_ETHERCAT

#if PROJECT_PART_ENABLE_BUS_PARALLEL

/// FMC 并行总线：对象索引先换算成寄存器窗口内的字节偏移做范围校验，
/// 校验通过后再以对象键调用平台注入的底层读写（真机平台函数按该键换算成
/// 实际寄存器地址访问内存映射空间）。
///
/// 地址换算：offset = ((index & 0x0FFF) | (sub & 0x0F)) * 4，即
///   4KB 对象空间（0x6000~0x6FFF）× 每对象槽 4 字节，子索引低 4 位并入偏移。
///   运控卡按轴偏移叠加对象索引（见 Cia402MotionCard::kAxisObjectStride），
///   因此默认 16KB 窗口可容纳 16 轴 × 256 对象槽。
class FmcTransport : public IBusTransport {
public:
    FmcTransport(int windowNo, uint32_t windowBase, uint32_t windowBytes,
                 BusWriteFn wr, BusReadFn rd)
        : window_(windowNo), base_(windowBase), bytes_(windowBytes),
          wr_(std::move(wr)), rd_(std::move(rd)) {}

    const char* busName() const override { return "FMC"; }
    int node() const override { return window_; }
    bool ready() const override {
        return wr_ != nullptr && rd_ != nullptr && bytes_ >= 4u;
    }

    int writeObject(uint32_t index, uint32_t sub, int32_t value) override {
        if (!ready()) return kErrBusNotReady;
        if (!encode(index, sub, 0)) return kErrBusAddress;
        return wr_(keyOf(index, sub), value);
    }
    int readObject(uint32_t index, uint32_t sub, int32_t& value) override {
        if (!ready()) return kErrBusNotReady;
        if (!encode(index, sub, 0)) return kErrBusAddress;
        return rd_(keyOf(index, sub), value);
    }

    /// 只做范围校验，不对外暴露偏移量（避免上层出现寄存器地址）
    bool encode(uint32_t index, uint32_t sub, uint32_t) const {
        if (index < 0x6000u || index > 0x6FFFu) return false;  // 只映射 CiA402 对象区
        uint32_t code = (index & 0x0FFFu) | (sub & 0x000Fu);
        return code * 4u + 4u <= bytes_;
    }

    uint32_t windowBase() const { return base_; }

private:
    int window_;
    uint32_t base_;
    uint32_t bytes_;
    BusWriteFn wr_;
    BusReadFn rd_;
};
#endif  // PROJECT_PART_ENABLE_BUS_PARALLEL

}  // namespace hal
}  // namespace RTOSDevControlModule
