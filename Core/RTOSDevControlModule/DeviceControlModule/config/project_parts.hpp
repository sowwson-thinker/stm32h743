#pragma once

// ============================================================================
// 项目组件启用逻辑的唯一入口（编译期形态裁剪）
//
// 用法（即"项目配置"的约定）：
//   * 只修改下面几个 0 / 1 宏，或在构建时用 -D 覆盖
//     （CMake 侧对应 RTOSDEV_BUS_ETHERCAT / RTOSDEV_BUS_PARALLEL /
//      RTOSDEV_RUNTIME_HW_CONFIG 三个选项）；
//   * 业务代码不要直接重组这些宏，统一使用本文件派生的
//     RTOSDevControlModule::project::EnableBusEthercat / busEnabled() / BusKind 等；
//   * 派生常量把"模块开关"翻译成"系统能力"，并在下面用 static_assert
//     保证非法组合在编译期就报错。
//
// 三个一级开关分别代表：
//   1. EtherCAT 通信方式（对象字典按从站过程映像寻址）
//   2. 并行总线（FMC：对象索引换算成寄存器窗口偏移）
//   3. 运行期硬件配置指令（默认关闭：硬件形态由本文件 + project_wiring.hpp
//      在装配期决定，设备控制指令只落到统一接口，不携带通信方式）
//
// 常见组合：
//   * 只有 EtherCAT 从站：BUS_ETHERCAT=1, BUS_PARALLEL=0（默认）
//   * 只有并行总线卡：  BUS_ETHERCAT=0, BUS_PARALLEL=1
//   * 两种总线都在：    BUS_ETHERCAT=1, BUS_PARALLEL=1
//   * 联调期允许上位机下硬件配置指令：RUNTIME_HW_CONFIG=1
//
// 关键约定：未启用的通信方式会连同其实现类一起从编译产物里裁掉——既省代码，
// 也让"本项目用了哪条总线"在编译期就是确定的，而不是运行期才由报文决定。
// ============================================================================

#ifndef PROJECT_PART_ENABLE_BUS_ETHERCAT
#    define PROJECT_PART_ENABLE_BUS_ETHERCAT 1
#endif
#ifndef PROJECT_PART_ENABLE_BUS_PARALLEL
#    define PROJECT_PART_ENABLE_BUS_PARALLEL 0
#endif
#ifndef PROJECT_PART_ENABLE_RUNTIME_HW_CONFIG
#    define PROJECT_PART_ENABLE_RUNTIME_HW_CONFIG 0
#endif

namespace RTOSDevControlModule {
namespace project {

/// 硬件通信方式：装配期由项目配置选定，设备控制指令不携带该维度
enum class BusKind {
    BoardDirect = 0,  // 板级直连（片内定时器 / GPIO，不经总线传输层）
    Ethercat    = 1,  // EtherCAT：对象字典按从站过程映像寻址
    Parallel    = 2,  // 并行总线（FMC）：对象索引换算成寄存器窗口偏移
};

inline constexpr bool EnableBusEthercat   = (PROJECT_PART_ENABLE_BUS_ETHERCAT != 0);
inline constexpr bool EnableBusParallel   = (PROJECT_PART_ENABLE_BUS_PARALLEL != 0);
inline constexpr bool EnableRuntimeHwConfig = (PROJECT_PART_ENABLE_RUNTIME_HW_CONFIG != 0);

/// 该通信方式是否被本项目的构建裁剪进来（板级直连恒可用）
inline constexpr bool busEnabled(BusKind kind) {
    return kind == BusKind::BoardDirect ||
           (kind == BusKind::Ethercat ? EnableBusEthercat : EnableBusParallel);
}

/// 通信方式名（诊断用；与运控卡实现上传出的总线名一致）
inline constexpr const char* busName(BusKind kind) {
    return kind == BusKind::Ethercat ? "ETHERCAT"
           : (kind == BusKind::Parallel ? "FMC" : "BOARD");
}

/// 至少启用一种硬件通信方式，否则项目无法对接任何外部硬件
static_assert(EnableBusEthercat || EnableBusParallel,
              "至少启用一种硬件通信方式：PROJECT_PART_ENABLE_BUS_ETHERCAT "
              "/ PROJECT_PART_ENABLE_BUS_PARALLEL");

}  // namespace project
}  // namespace RTOSDevControlModule
