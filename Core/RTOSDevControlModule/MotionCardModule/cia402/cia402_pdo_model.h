#pragma once

// ============================================================================
// CiA402 对象字典软件模型（带回环自检能力）
//
// 用途：
//   * PC 仿真：作为"从站对象字典 + 卡固件"的替身，让无硬件的整条配置链路可验证；
//   * 真机：本板暂时未接实际从站时，作为过程映像的自检替身（写进去读得回来，
//     状态字按 CiA402 语义变化），便于在接驱动器前先验证配置指令与指令通道。
//
// 接上真实驱动器后，把总线底层的读写函数换成 ESC 过程映像 / 寄存器访问即可，
// 本模型不再参与（它只出现在平台注入的底层读写里）。
//
// 约定：所有对象以"对象键"=(index << 16) | sub 寻址，轴间偏移由卡实现叠加。
// ============================================================================

#include <cstdint>
#include <map>

#include "MotionCardModule/bus/bus_transport.h"

namespace RTOSDevControlModule {
namespace hal {

class Cia402PdoModel {
public:
    /// 写一个对象：模拟卡固件对控制字 / 目标位置 / 运行模式的响应
    int write(uint32_t objKey, int32_t v) {
        uint32_t index = objKey >> 16;
        if (index == cia402::kPositionTar) {
            target_ = v;
            pos_ = v;                                  // 仿真立即到位
            sw_ |= cia402::kSwTargetReached;
        } else if (index == cia402::kControlWord) {
            cw_ = v;
            if ((cw_ & cia402::kCwEnableOperation) == cia402::kCwEnableOperation) {
                sw_ |= cia402::kSwOperationEnabled;
            }
            // 快速停机字：撤使能。这里用"控制字取值"判断，而不是拿 QuickStop
            // 位与使能字做掩码相交——两者共用低位，位测试会退化成恒假条件。
            if (v == cia402::kCwQuickStop) {
                sw_ &= ~cia402::kSwOperationEnabled;   // 急停：退出使能
            }
            if ((cw_ & cia402::kCwFaultReset) != 0) {
                sw_ &= ~cia402::kSwFault;              // 故障复位
            }
            if (mode_ == cia402::kModeHoming &&
                (cw_ & cia402::kCwNewSetPoint) != 0) {
                pos_ = 0;                              // 回零：位置清零 + 原点信号
                sw_ |= cia402::kSwHomeSignal | cia402::kSwTargetReached;
            }
        } else if (index == cia402::kPositionAct) {
            pos_ = v;
        } else if (index == cia402::kModesOfOp) {
            mode_ = v;
            od_[objKey] = v;
        } else if (index == cia402::kProfileVel) {
            od_[objKey] = v;
            if (mode_ == cia402::kModeProfileVelocity) {
                sw_ &= ~cia402::kSwTargetReached;      // 速度模式=连续运动中
            }
        } else if (index >= 0x6000u && index <= 0x6FFFu) {
            od_[objKey] = v;
        } else {
            return kErrBusAddress;
        }
        return 0;
    }

    /// 读一个对象：状态字 / 控制字 / 位置 / 模式由模型给出，其余查对象字典
    int read(uint32_t objKey, int32_t& v) {
        uint32_t index = objKey >> 16;
        if (index == cia402::kStatusWord)  { v = sw_; return 0; }
        if (index == cia402::kControlWord) { v = cw_; return 0; }
        if (index == cia402::kPositionAct) { v = pos_; return 0; }
        if (index == cia402::kPositionTar) { v = target_; return 0; }
        if (index == cia402::kModesDisp)   { v = mode_; return 0; }
        if (index >= 0x6000u && index <= 0x6FFFu) {
            std::map<uint32_t, int32_t>::const_iterator it = od_.find(objKey);
            v = (it == od_.end()) ? 0 : it->second;
            return 0;
        }
        return kErrBusAddress;
    }

    /// 注入一个状态位（模拟限位 / 原点 / 报警），用于边界场景自检
    void setStatusBit(int32_t bit, bool on) {
        if (on) sw_ |= bit; else sw_ &= ~bit;
    }

private:
    int32_t cw_ = 0, sw_ = 0, pos_ = 0, target_ = 0, mode_ = 0;
    std::map<uint32_t, int32_t> od_;
};

}  // namespace hal
}  // namespace RTOSDevControlModule
