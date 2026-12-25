#pragma once

// ============================================================================
// 总线传输对象工厂（装配期装配用）
//
// 按项目配置选定的通信方式创建传输对象：未在 project_parts.hpp 中启用的方式，
// 其实现类根本不会被编译进来，这里直接返回 nullptr——上层据此报"该通信方式
// 未纳入本构建"，而不是运行期才失败。
//
// 本层不依赖任何 OS 与芯片头文件，主机与真机共用同一份逻辑。
// ============================================================================

#include <cstdint>
#include <memory>
#include <utility>

#include "DeviceControlModule/config/project_parts.hpp"
#include "MotionCardModule/bus/bus_transport.h"

namespace RTOSDevControlModule {
namespace hal {

/// 按装配期选定的通信方式创建总线传输对象。
///   * kind == Ethercat  -> EthercatTransport（需 PROJECT_PART_ENABLE_BUS_ETHERCAT）
///   * kind == Parallel  -> FmcTransport（需 PROJECT_PART_ENABLE_BUS_PARALLEL）
///   * kind == BoardDirect 或该方式被裁剪 -> nullptr（板级直连卡不经总线传输层）
inline std::unique_ptr<IBusTransport> makeBusTransport(project::BusKind kind, int node,
                                                       uint32_t windowBase,
                                                       uint32_t windowBytes, BusWriteFn wr,
                                                       BusReadFn rd) {
    if (kind == project::BusKind::Ethercat) {
#if PROJECT_PART_ENABLE_BUS_ETHERCAT
        return std::unique_ptr<IBusTransport>(
            new EthercatTransport(node, std::move(wr), std::move(rd)));
#endif
    } else if (kind == project::BusKind::Parallel) {
#if PROJECT_PART_ENABLE_BUS_PARALLEL
        return std::unique_ptr<IBusTransport>(
            new FmcTransport(node, windowBase, windowBytes, std::move(wr), std::move(rd)));
#endif
    }
    // 未启用的通信方式：参数仅用于编译期消除未使用告警，不参与运行
    (void)node; (void)windowBase; (void)windowBytes; (void)wr; (void)rd;
    return nullptr;
}

}  // namespace hal
}  // namespace RTOSDevControlModule
