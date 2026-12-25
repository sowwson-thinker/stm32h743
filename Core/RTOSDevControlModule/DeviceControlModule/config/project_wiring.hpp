#pragma once

// ============================================================================
// 项目接线表（装配期的硬件形态声明，编译期常量）
//
// 这里回答的问题是"本项目在装配期要接哪些东西、各自走哪条通信方式"：
//   * 每张运控卡：卡 GUID / 名称 / 型号 + 轴表 + 该卡走哪条硬件通信方式
//     （EtherCAT 从站号、并行总线窗口参数、脉冲当量）；
//   * 每台设备、每台视觉：GUID / 名称 / 型号。
//
// 与 project_parts.hpp 的分工：
//   project_parts.hpp    —— 编译期开关：本项目把哪几种通信方式编进产物（裁剪）；
//   project_wiring.hpp   —— 装配期声明：本项目实际接了哪些卡/设备/视觉，各走哪条方式。
// 二者不一致会在编译期被下面的 static_assert 直接拦下。
//
// 关键点：硬件通信方式在这里确定，设备控制指令只落到统一接口（IMotionCardInterface
// 等），不携带总线维度，也不参与"用哪条总线"的决策。
// ============================================================================

#include <cstdint>

#include "DeviceControlModule/config/project_parts.hpp"

namespace RTOSDevControlModule {
namespace project {

/// 一根逻辑轴在卡上的物理轴号（电气层轴 GUID 即业务侧逻辑轴 GUID）
struct AxisWiring {
    const char* guid;
    const char* alias;
    int index;
};

/// 一张运控卡的装配声明
struct CardWiring {
    const char* guid;
    const char* name;
    const char* type;         // 型号关键字：选定接口实现类
    BusKind bus;              // 硬件通信方式（装配期决定）
    int node;                 // EtherCAT 从站号 / 并行总线窗口号
    uint32_t windowBase;      // 并行总线窗口基址（其它方式忽略）
    uint32_t windowBytes;     // 并行总线窗口长度（字节）
    double pulsePerUnit;      // 脉冲当量：1 user unit 对应脉冲数
    int axisCount;            // 本卡轴数（不得超过 axes 容量）
    AxisWiring axes[2];       // 单卡轴表（本工程每卡最多 2 轴）
};

struct DeviceWiring {
    const char* guid;
    const char* name;
    const char* type;
};

struct VisionWiring {
    const char* guid;
    const char* name;
    const char* type;
};

#if defined(RTOSDEV_TARGET_POSIX)

// ------------------------- 主机（PC 仿真）项目形态 -------------------------
inline constexpr CardWiring kMotionCards[] = {
    // 板级脉冲卡：片内直连，不经总线传输层（型号由板级平台注册）
    {"CARD-G5-0001", "虚拟脉冲步进轴卡", "STEP_PULSE",
     BusKind::BoardDirect, 0, 0u, 0u, 1000.0, 2,
     {{"AXIS-Z-0001", "Z", 0}, {"AXIS-Y-0001", "Y", 1}}},
#if PROJECT_PART_ENABLE_BUS_ETHERCAT
    // EtherCAT 卡：对象字典按从站过程映像寻址
    {"CARD-ECAT-0001", "EtherCAT CiA402 卡", "CIA402_MOTION_CARD",
     BusKind::Ethercat, 7, 0u, 0u, 10000.0, 2,
     {{"AXIS-ECAT-0", "X", 0}, {"AXIS-ECAT-1", "Y", 1}}},
#endif
#if PROJECT_PART_ENABLE_BUS_PARALLEL
    // 并行总线（FMC）卡：对象索引换算成寄存器窗口字节偏移
    {"CARD-FMC-0001", "并口 CiA402 卡", "CIA402_MOTION_CARD",
     BusKind::Parallel, 1, 0x60000000u, 16384u, 1000.0, 1,
     {{"AXIS-FMC-0", "X", 0}, {nullptr, nullptr, 0}}},
#endif
};
inline constexpr DeviceWiring kDevices[] = {
    {"DEV-G5-0001", "虚拟IO设备", "GKG_IO"},
};
inline constexpr VisionWiring kVisions[] = {
    {"VISION-VIRTUAL", "虚拟视觉", "VIRTUAL_VISION"},
};

#else

// ------------------------- 真机（STM32）项目形态 -------------------------
inline constexpr CardWiring kMotionCards[] = {
    // 板级脉冲步进卡：真机由定时器直驱（motor_h743），不经总线传输层
    {"CARD-GKG-0001", "GKG 脉冲步进轴卡", "STEP_PULSE",
     BusKind::BoardDirect, 0, 0u, 0u, 1000.0, 1,
     {{"AXIS-Z-0001", "Z", 0}, {nullptr, nullptr, 0}}},
#if PROJECT_PART_ENABLE_BUS_ETHERCAT
    // EtherCAT 卡：接上真实从站后，底层读写换成 ESC 过程映像访问
    {"CARD-ECAT-0001", "EtherCAT CiA402 卡", "CIA402_MOTION_CARD",
     BusKind::Ethercat, 7, 0u, 0u, 10000.0, 2,
     {{"AXIS-ECAT-0", "X", 0}, {"AXIS-ECAT-1", "Y", 1}}},
#endif
#if PROJECT_PART_ENABLE_BUS_PARALLEL
    // 并行总线（FMC）卡：底层读写换成寄存器窗口内存映射访问
    {"CARD-FMC-0001", "并口 CiA402 卡", "CIA402_MOTION_CARD",
     BusKind::Parallel, 1, 0x60000000u, 16384u, 1000.0, 1,
     {{"AXIS-FMC-0", "X", 0}, {nullptr, nullptr, 0}}},
#endif
};
inline constexpr DeviceWiring kDevices[] = {
    {"DEV-GKG-0001", "GKG IO/压力设备", "GKG_IO"},
};
inline constexpr VisionWiring kVisions[] = {
    {"VISION-NONE", "本板未接视觉", "NONE"},
};

#endif  // RTOSDEV_TARGET_POSIX

inline constexpr int kMotionCardCount = int(sizeof(kMotionCards) / sizeof(kMotionCards[0]));
inline constexpr int kDeviceCount     = int(sizeof(kDevices) / sizeof(kDevices[0]));
inline constexpr int kVisionCount     = int(sizeof(kVisions) / sizeof(kVisions[0]));

/// 编译期约束：接线表里用到的通信方式必须在 project_parts.hpp 里被启用
inline constexpr bool wiringBusesEnabled() {
    for (int i = 0; i < kMotionCardCount; ++i) {
        if (!busEnabled(kMotionCards[i].bus)) return false;
    }
    return true;
}
static_assert(wiringBusesEnabled(),
              "接线表引用了未启用的硬件通信方式：请在 project_parts.hpp 打开对应总线，"
              "或在本文件去掉该卡的接线声明");

}  // namespace project
}  // namespace RTOSDevControlModule
