#pragma once

// ============================================================================
// 主机端总线端口（PC 仿真）
//
// 对应项目装配层的平台实现点：把"主机侧该通信方式的底层读写函数"注入传输对象。
//   * EtherCAT / 并行总线：底层读写落到内存对象字典模型（Cia402PdoModel），
//     让无硬件的整条配置链路可验证（写进去读得回来，状态字按 CiA402 语义变化）；
//   * 板级直连卡不经总线传输层，本函数对 BusKind::BoardDirect 返回 nullptr。
//
// 接真实从站时，只需把下面两个 lambda 换成 ESS/寄存器访问，其余代码不动。
// ============================================================================

#include <cstdint>
#include <memory>

#include "DeviceControlModule/config/project_wiring.hpp"
#include "MotionCardModule/bus/bus_factory.h"
#include "MotionCardModule/cia402/cia402_pdo_model.h"

namespace RTOSDevControlModule {
namespace project {

std::unique_ptr<hal::IBusTransport> makePlatformBusTransport(const CardWiring& wiring) {
    if (wiring.bus == BusKind::BoardDirect) return nullptr;

    // 每张卡一份过程映像模型（各卡互不干扰，便于按卡断言）
    std::shared_ptr<hal::Cia402PdoModel> model(new hal::Cia402PdoModel());
    hal::BusWriteFn wr = [model](uint32_t addr, int32_t value) { return model->write(addr, value); };
    hal::BusReadFn rd = [model](uint32_t addr, int32_t& value) { return model->read(addr, value); };

    return hal::makeBusTransport(wiring.bus, wiring.node, wiring.windowBase, wiring.windowBytes,
                                 std::move(wr), std::move(rd));
}

}  // namespace project
}  // namespace RTOSDevControlModule
