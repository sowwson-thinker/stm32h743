cmake_minimum_required(VERSION 3.10)
project(RTOSDevControlModule CXX)

set(CMAKE_CXX_STANDARD 17)
set(CMAKE_CXX_STANDARD_REQUIRED ON)

if(NOT CMAKE_BUILD_TYPE)
    set(CMAKE_BUILD_TYPE Release)
endif()

# ============================================================================
# 分模块构建：代码按模块分目录，构建脚本按模块分库，Keil 工程按模块分 Group，
# 三处一一对应（DeviceControlModule / NetworkModule / AxisCardModule / CommonModule）。
#
# 真机（Keil / STM32H743）编同一份源码，另加两条 port 源文件：
#   NetworkModule/transport/lwip/rtosdev_lwip_bridge.cpp     （LwIP raw TCP 传输）
#   AxisCardModule/platform/stm32/rtosdev_stm32_platform.cpp（板级硬件落点）
# 这里只编主机（POSIX）侧，用于 PC 端全链路验证。
# ============================================================================

# ---- 项目配置：硬件形态与通信方式在装配期装载/裁剪（见 DeviceControlModule/config）----
# 关掉某条通信方式，它的实现类连同传输层代码都不会被编进产物；
# 打开运行期硬件配置指令，RegisterAxisCard 等增量装配指令才会被注册。
option(RTOSDEV_BUS_ETHERCAT    "启用 EtherCAT 通信方式" ON)
option(RTOSDEV_BUS_PARALLEL    "启用并行总线(FMC)通信方式" OFF)
option(RTOSDEV_RUNTIME_HW_CONFIG "允许运行期下发硬件配置指令" OFF)

# 工程根目录进 include path，模块内使用 "DeviceControlModule/core/xxx.h" 这类模块化相对路径。
set(RTOSDEV_ROOT ${CMAKE_CURRENT_SOURCE_DIR})

set(RTOSDEV_WARN_FLAGS "")
if(CMAKE_CXX_COMPILER_ID MATCHES "GNU|Clang")
    set(RTOSDEV_WARN_FLAGS -Wall -Wextra -Werror)
endif()

function(rtosdev_module_warnings tgt)
    if(CMAKE_CXX_COMPILER_ID MATCHES "GNU|Clang")
        target_compile_options(${tgt} PRIVATE ${RTOSDEV_WARN_FLAGS})
    endif()
endfunction()

# ---------------------------------------------------------------- 模块 1：公共支撑
# JSON（自带，零第三方）、键值参数表、OS 时间抽象（主机 POSIX / 真机 FreeRTOS）
add_library(rtosdev_common STATIC
    CommonModule/json/mini_json.cpp
    CommonModule/param/param_list.cpp)
target_include_directories(rtosdev_common PUBLIC ${RTOSDEV_ROOT})
target_compile_definitions(rtosdev_common PUBLIC RTOSDEV_TARGET_POSIX)
rtosdev_module_warnings(rtosdev_common)

# ---------------------------------------------------------------- 模块 2：运控卡底层硬件
# 硬件接口抽象、板级类型注册表、总线传输（EtherCAT / 并行总线）、CiA402 卡实现。
# 本模块全部为接口/模板头，逻辑随使用方实例化；总线差异只压在本模块内部。
add_library(rtosdev_axiscard INTERFACE)
target_include_directories(rtosdev_axiscard INTERFACE ${RTOSDEV_ROOT})

# ---------------------------------------------------------------- 模块 3：TCP 通信与拆包
# 分帧/拆包 FrameCodec、协议外壳 CommProtocol、通讯对象 CommObject、主机 TCP 传输。
add_library(rtosdev_network STATIC
    NetworkModule/transport/posix/posix_tcp_server.cpp)
target_include_directories(rtosdev_network PUBLIC ${RTOSDEV_ROOT})
target_link_libraries(rtosdev_network PUBLIC rtosdev_common rtosdev_axiscard)
rtosdev_module_warnings(rtosdev_network)

# ---------------------------------------------------------------- 模块 4：设备控制模块
# G5 业务指令执行器 + 插件管理 + 5 组业务指令、模块电气管理、轴锁、回调、三工厂、装配入口。
add_library(rtosdev_devcontrol STATIC
    DeviceControlModule/electric/axis_lock_manager.cpp
    DeviceControlModule/factory/driver_factories.cpp
    DeviceControlModule/param/dev_control_param_binder.cpp
    DeviceControlModule/core/dev_control_cmd_executor.cpp
    DeviceControlModule/core/dev_control_commands_axis.cpp
    DeviceControlModule/core/dev_control_commands_io.cpp
    DeviceControlModule/core/dev_control_commands_vision.cpp
    DeviceControlModule/core/dev_control_commands_rfid.cpp
    DeviceControlModule/core/dev_control_commands_system.cpp)
target_include_directories(rtosdev_devcontrol PUBLIC ${RTOSDEV_ROOT})
target_link_libraries(rtosdev_devcontrol PUBLIC rtosdev_common rtosdev_axiscard rtosdev_network)
target_compile_definitions(rtosdev_devcontrol PUBLIC
    PROJECT_PART_ENABLE_BUS_ETHERCAT=$<BOOL:${RTOSDEV_BUS_ETHERCAT}>
    PROJECT_PART_ENABLE_BUS_PARALLEL=$<BOOL:${RTOSDEV_BUS_PARALLEL}>
    PROJECT_PART_ENABLE_RUNTIME_HW_CONFIG=$<BOOL:${RTOSDEV_RUNTIME_HW_CONFIG}>)
rtosdev_module_warnings(rtosdev_devcontrol)

# 顶层聚合目标：链接全部模块（示例 / 测试 / 应用直接用这一个）。
add_library(rtosdev_all INTERFACE)
target_link_libraries(rtosdev_all INTERFACE
    rtosdev_devcontrol rtosdev_network rtosdev_axiscard rtosdev_common)

find_package(Threads REQUIRED)

add_executable(host_demo examples/host_demo.cpp)
target_link_libraries(host_demo PRIVATE rtosdev_all Threads::Threads)
rtosdev_module_warnings(host_demo)

enable_testing()
add_test(NAME selftest COMMAND host_demo --selftest)

add_executable(memory_only_test test/memory_only_test.cpp)
target_link_libraries(memory_only_test PRIVATE rtosdev_all Threads::Threads)
rtosdev_module_warnings(memory_only_test)
add_test(NAME memory_only COMMAND memory_only_test)

# 扩展示例：新增一台设备 + 新增一条设备专用业务指令（不改框架源码）
add_executable(expand_device_example examples/expand_device_example.cpp)
target_link_libraries(expand_device_example PRIVATE rtosdev_all Threads::Threads)
rtosdev_module_warnings(expand_device_example)
add_test(NAME expand_device COMMAND expand_device_example)

# 命令执行分级 / 阻塞取件测试：快命令就地执行，阻塞型运动命令走命令通道
add_executable(command_scheduling_test test/command_scheduling_test.cpp)
target_link_libraries(command_scheduling_test PRIVATE rtosdev_all Threads::Threads)
rtosdev_module_warnings(command_scheduling_test)
add_test(NAME command_scheduling COMMAND command_scheduling_test)

# 分帧器边界与健壮性测试：伪长度前缀 / 截断帧 / 错位重同步 / 粘包半包
add_executable(frame_boundary_test test/frame_boundary_test.cpp)
target_link_libraries(frame_boundary_test PRIVATE rtosdev_all Threads::Threads)
# 加固分帧（4 字节魔数 + 长度帧头）：断言方向默认指向"加固后行为"，
# 回归"伪长度前缀 / 截断帧不再吞掉后续真帧"。
target_compile_definitions(frame_boundary_test PRIVATE RTOSDEV_FRAME_HARDENED=1)
rtosdev_module_warnings(frame_boundary_test)
add_test(NAME frame_boundary COMMAND frame_boundary_test)
