# RTOS 设备控制框架移植到 STM32H743 + FreeRTOS + LwIP 的 MDK 集成说明

本目录框架（源码根 `RTOSDevControlModule/`，命名空间统一为 `RTOSDevControlModule`）已在 PC（POSIX）端用 C++17 完整验证「TCP 收命令 → 分帧 → 协议解析 → G5 业务指令执行回调 → 卡驱动共同落点 → 回包」全链路。本说明指导把同一套平台无关代码加入现有 Keil（Arm Compiler 6）工程，并通过 LwIP raw/callback API 接入真机网络，**不改动已跑通的 LwIP 配置**。

> 主机端验证：在工程根目录 `cmake -S . -B build -G Ninja && ninja -C build && ./build/host_demo --selftest`，零警告编译，自检全过。

---

## 1. 架构对象与代码对应（对齐流程框图）

| 框图对象 | 命名空间/类 | 头文件 |
| --- | --- | --- |
| 通讯对象 | `RTOSDevControlModule::comm::CommObject` | `NetworkModule/object/comm_object.h` |
| 分帧（4 字节大端长度前缀 + JSON） | `RTOSDevControlModule::comm::FrameCodec` | `NetworkModule/frame/frame_codec.h` |
| 报文外壳 Open/Close/ExecCmd | `RTOSDevControlModule::comm::CommProtocol` | `NetworkModule/protocol/comm_protocol.h` |
| 设备控制模块指令执行对象 | `RTOSDevControlModule::core::DevControlCmdExecutor` | `DeviceControlModule/core/dev_control_cmd_executor.h` |
| 指令插件管理对象 | `RTOSDevControlModule::core::DevControlCmdPluginManager` | `DeviceControlModule/core/dev_control_cmd_plugin_manager.h` |
| 设备控制指令接口 + 29 条业务指令 + 4 条系统配置指令 | `RTOSDevControlModule::core::IDevControlCmd` 及 5 个 `dev_control_commands_*.cpp` | `DeviceControlModule/core/idev_control_cmd.h` |
| 指令执行上下文（逻辑轴绑定 + 轴锁） | `RTOSDevControlModule::core::DevControlContext` | `DeviceControlModule/core/dev_control_context.h` |
| 模块电气管理对象（配置中心：整包 build + 增量注册） | `RTOSDevControlModule::electric::ModuleElectricalManager` | `DeviceControlModule/electric/module_electrical_manager.h` |
| 轴锁管理 | `RTOSDevControlModule::electric::AxisLockManager` | `DeviceControlModule/electric/axis_lock_manager.h` |
| 设备控制指令回调对象（多设备可注册、按主题分发） | `RTOSDevControlModule::electric::DevControlCallbackHub` + `IDevControlCallback` | `DeviceControlModule/electric/dev_control_callback.h` |
| 运控卡/设备/视觉三个驱动工厂对象（内建接口注册表） | `RTOSDevControlModule::electric::MotionCardDriverFactory` / `DeviceDriverFactory` / `VisionDriverFactory` | `DeviceControlModule/factory/driver_factories.h` |
| 板级接口类型注册表（平台兜底） | `RTOSDevControlModule::hal::HardwarePlatform` | `MotionCardModule/interface/hardware_platform.h` |
| 运控卡/设备/视觉硬件接口 | `RTOSDevControlModule::hal::IMotionCardInterface` / `IDeviceInterface` / `IVisionInterface` | `MotionCardModule/interface/hardware_interface.h` |
| 设备控制模块装配入口 | `RTOSDevControlModule::app::DevControlModuleMng` | `DeviceControlModule/app/dev_control_module_mng.h` |
| JSON | `RTOSDevControlModule::gf::mini_json` | `CommonModule/json/mini_json.h` |

---

## 2. 按模块加入 Keil 工程

框架按模块分目录、分库、也分 Keil Group，三处同名同边界。在 Keil 里建 **4 个 Group**（Group 名 → 源文件）：

```text
RTOSDevControlModule/DeviceControlModule          ← 设备控制模块（G5 业务指令 + 电气管理 + 三工厂）
    DeviceControlModule/electric/axis_lock_manager.cpp
    DeviceControlModule/factory/driver_factories.cpp
    DeviceControlModule/param/dev_control_param_binder.cpp
    DeviceControlModule/core/dev_control_cmd_executor.cpp
    DeviceControlModule/core/dev_control_commands_motion.cpp
    DeviceControlModule/core/dev_control_commands_io.cpp
    DeviceControlModule/core/dev_control_commands_vision.cpp
    DeviceControlModule/core/dev_control_commands_rfid.cpp
    DeviceControlModule/core/dev_control_commands_system.cpp

RTOSDevControlModule/NetworkModule                ← TCP 通信与拆包模块（分帧 / 协议 / 通讯对象 / LwIP 传输）
    NetworkModule/transport/lwip/rtosdev_lwip_bridge.cpp

RTOSDevControlModule/MotionCardModule             ← 运控卡底层硬件模块（接口 / 总线传输 / CiA402 / 板级落点）
    MotionCardModule/platform/stm32/rtosdev_stm32_platform.cpp

RTOSDevControlModule/CommonModule                 ← 公共支撑（自带 JSON、参数表、OS 时间抽象）
    CommonModule/json/mini_json.cpp
    CommonModule/param/param_list.cpp
```

> `NetworkModule/frame`、`protocol`、`object` 与 `MotionCardModule/interface`、`bus`、`cia402`、
> `platform/sim` 以及 `DeviceControlModule/{app,config}` 全部是头文件（接口/模板/配置表），
> **不必加进 Group**，只配 include 路径即可。
> POSIX 仿真文件（`NetworkModule/transport/posix/*`、`examples/*`、`test/*`）**不要**加进 Keil。

已经按上述分组生成好一份工程文件：`mdk_integration/MDK-ARM/RTOSDevControlModule.uvprojx`。
它以现有 MDK 工程为底，保留原有 Target / 器件 / 分散加载 / EtherCAT 源组，新增上述 4 个模块 Group，
并已配好 include 路径、目标宏与项目配置开关 —— 可直接打开，或对照它在现有工程里手工加组。

### 2.1 文件放置

把 `RTOSDevControlModule/` 整个目录放到 Keil 工程的上一级（即与 `Core/`、`Drivers/`、`Middlewares/`、`LWIP/`、`MDK-ARM/` 同级）：

```text
stm32h743-main/
  Core/  Drivers/  Middlewares/  LWIP/
  RTOSDevControlModule/             ← 框架目录放这里
  MDK-ARM/
    GKG_ECAST.uvprojx               ← 你原来的工程
    RTOSDevControlModule.uvprojx    ← 复制自 mdk_integration/MDK-ARM/
```

生成的工程文件里，模块文件路径都写成 `..\RTOSDevControlModule\...`，include path 追加 `../RTOSDevControlModule`，
与上面的摆放方式对应；照此摆放后可直接编译，无需再改路径。

### 2.2 include 路径

使所有 `#include "DeviceControlModule/..."` 这类模块化路径可解析：把「`RTOSDevControlModule` 目录本身」加入 include path（Options → C/C++ → Include Paths）。

### 2.3 编译开关与语言选项

- 语言标准：`-std=c++17`（AC6 用 `gnu++17`）。
- 工程已开：`-fno-exceptions -fno-rtti -fno-threadsafe-statics -fno-use-cxa-atexit`，本框架按此约束编写（错误用返回码/响应 errorMsg，不抛异常；不用 RTTI；命令为显式注册，不依赖静态自注册）。
- 定义目标宏（真机必须显式定义 `RTOSDEV_TARGET_FREERTOS`，它决定 OS 抽象层走 CMSIS-RTOS2 分支；`RTOSDEV_TARGET_STM32` 只作板级区分、源码不引用）：`RTOSDEV_TARGET_FREERTOS`（可同时保留 `RTOSDEV_TARGET_STM32`）。
- 已与现有工程的 `FreeRTOS.h`、`task.h`、`lwip/tcp.h` 等头路径兼容，无需额外改动。

**必须关掉 MicroLib**（Options → Target → Use MicroLIB 取消勾选）。MicroLib 不含 C++ 标准库，
框架用到 `std::map` / `std::string` / `std::vector` 等，开 MicroLib 会在链接期报
`operator new` / `std::__throw_length_error` 一类符号缺失。生成的 uvprojx 已把 `<useUlib>` 置 0。

**真机不要直接用 `std::mutex` / `std::thread` / 异常语法**（Arm Compiler 6 的 C++ 标准库限制，详见第 6 节）。
框架的并发保护已统一收敛到 `CommonModule/os/os_mutex.h`：`os::Mutex` + `os::LockGuard` 在真机映射到
CMSIS-RTOS2（`osMutexNew` / `osMutexAcquire` / `osMutexRelease`），在主机映射到 `std::mutex`，用法与
`std::lock_guard` 相同。自行新增的模块请沿用 `os::` 抽象，不要直接 `#include <mutex>`。

**项目配置开关**（决定装配期装载哪些硬件形态，与 CMake 选项同名同义）：

```text
RTOSDEV_TARGET_FREERTOS                    // 目标平台（真机必定义，OS 抽象层据此走 CMSIS-RTOS2）
PROJECT_PART_ENABLE_BUS_ETHERCAT=1         // 启用 EtherCAT 通信方式
PROJECT_PART_ENABLE_BUS_PARALLEL=0         // 启用并行总线(FMC)通信方式
PROJECT_PART_ENABLE_RUNTIME_HW_CONFIG=0    // 是否允许运行期下发硬件配置指令
```

上面五项已写进生成的 uvprojx 的 `Define` 栏；改硬件形态只需改这几个开关并重新编译，
未启用的通信方式连同其实现类都不会进产物。

---

## 3. 为什么用 LwIP raw/callback API

现有工程 `lwipopts.h` 未开 `LWIP_SOCKET` / `LWIP_NETCONN`，因此不能用 BSD socket。框架的真机传输层 `rtosdev_lwip_bridge.cpp` 采用 raw/callback API：

- `RTOSDEV_TcpStart()` 通过 `tcpip_callback()` 在 tcpip 线程上下文安全执行 `tcp_new/bind/listen`，可在任意任务调用且立即返回；
- 每条连接 `accept` 时创建一个 `CommObject` 并接入命令通道；`recv` 回调把 `pbuf` 链喂给它，
  对每帧做「分帧 + 分级」：**快命令就地执行并回包**，**阻塞型运动命令投命令通道**（不独占 tcpip 线程）；
- 回包统一投发送队列、经 `tcpip_callback()` 唤醒 tcpip 线程用 `tcp_write` 分片 + `tcp_output` 发出，遇 `ERR_MEM` 短暂让出重试；
- `MX_LWIP_Init()` 已在 `main.c` 调用，tcpip 线程已存在，任务里无需再次 `tcpip_init`。

`RTOSDevControlModule_platform.cpp` 用板载 C 驱动实现三个硬件接口（共同落点）：

| 框架接口 | 真机落点 | 现有 C 驱动符号 |
| --- | --- | --- |
| `IMotionCardInterface` | 脉冲型步进单轴 | `motor_init/motor_enable/motor_dir/motor_set_pulse_freq/motor_stop` |
| `IDeviceInterface` | LED 数字输出 / KEY 数字输入 / 压力模拟量 | `APP_IO_Init/ReadDigitalInputs/WriteDigitalOutputs`、`g_pressure.i32Pressure_mN` |
| `IVisionInterface` | 本板无相机 | 返回未就绪占位 |

> 绝对/相对定位当前按「频率 + 方向」脉冲输出并以（距离/频率）软估算到位；接入 EtherCAT CiA402 后只需在 `Stm32MotionCard` 内替换为 PDO 写对象字典，**上层业务指令与命令 ID 不变**。

---

## 4. 在 FreeRTOS 任务里接入

参考 `mdk_integration/app_task_tcp_devctrl.c`，在现有 `StartTcpCommandTask`（建议 `osPriorityAboveNormal`、栈 ≥16KB）中：

```c
#include "NetworkModule/transport/lwip/rtosdev_lwip_bridge.h"   // 纯 C 接口，C 文件可直接包含

void StartTcpCommandTask(void *argument)
{
    (void)argument;
    RTOSDEV_Init();                                        // 建硬件平台 / 电气配置 / 模块 / 命令通道（仅一次）
    RTOSDEV_TcpStart(9000);                                // 经 tcpip_callback 建立监听
    RTOSDEV_CommandTaskStart(RTOSDEV_PRIO_CMD_EXECUTE);    // 启动阻塞取件的命令任务（优先级 24）
    for (;;) {
        RTOSDEV_TcpPoll();                                 // 系统侧维护（收发/执行不在此任务）
        osDelay(100);
    }
}
```

阻塞型运动命令（等待到位）已由独立命令任务执行，不再占用 tcpip 线程；命令任务平时阻塞在 `osMessageQueueGet` 上、不占 CPU。
命令任务优先级 `RTOSDEV_PRIO_CMD_EXECUTE(24)` 严格低于运控卡通信任务(48)；
`freertos.c` / `lwipopts.h` 的完整接线见 `mdk_integration/freertos_priority_reference.md`，原理与代码位置见 `docs/实时性改造说明.md`。

---

## 5. 协议与命令

### 5.1 报文

- 帧：`[4 字节大端长度 N][N 字节 UTF-8 JSON]`。
- 请求外壳：`{"Func":"ExecCmd","CmdID":"<业务指令名>","Param":{ ... }}`；另有 `Open`/`Close`。
- 响应外壳：`{"Success":true,"ErrCode":0,"JsResult":"<转义后的结果 JSON>"}`。
- 结果 JSON 固定含 `Result`（`"0"` 成功）、失败含 `errorMsg`，按指令返回 `data`，语义对齐 G5 `DevControlCmd_Response_Base`。

### 5.2 业务指令（29 条，ID 与 G5 常量值/名称一致）

单轴 5：`SingleAxisAbsoluteMove`、`SingleAxisRelativeMove`、`SingleAxisGoHome`、`SingleAxisVelocityMove`、`SingleAxisStop`
多轴 4：`TwoAxisLinearInterpolation`、`ThreeAxisLinearInterpolation`、`TwoAxisArcInterpolation`、`ThreeAxisArcInterpolation`
视觉 10：`VisionTrigger`、`VisionSwitchLight`、`VisionSwitchLightByConfigName`、`VisionSwitchLightLevel`、`VisionSwitchLightLevelByConfigName`、`VisionInit`、`VisionAutoCalibExposure`、`VisionAutoCalibLightLevel`、`SearchMark`、`SearchMarkByPosition`
IO 3：`SetIOOutput`、`GetIOInput`、`WaitIOInput`
RFID 3：`ConnectRFID`、`ReadRFID`、`WriteRFID`
CategoryA 4：`SingleAxisAbsoluteMoveA`、`SingleAxisRelativeMoveA`、`SingleAxisGoHomeA`、`SingleAxisStopA`

### 5.3 寻址（逻辑轴 GUID + 轴绑定表）

对齐 G5 `AxisControlCmdBase`：上位机传**逻辑轴 GUID**，执行器经平台装配建立的「逻辑轴 GUID →（运控卡，物理轴号）」绑定表解析；运动命令内部对目标物理轴做瞬时加锁/解锁，外部查询恒为未占用。

### 5.4 示例

单轴绝对移动：

```json
{"Func":"ExecCmd","CmdID":"SingleAxisAbsoluteMove",
 "Param":{"CommandParam":{"LogicAxis":"AXIS-Z-0001","Speed":100,"Acceleration":500,"TargetPosition":88.8}}}
```

两轴直线插补：

```json
{"Func":"ExecCmd","CmdID":"TwoAxisLinearInterpolation",
 "Param":{"AxisGuids":["AXIS-Z-0001","AXIS-Y-0001"],
          "TargetPosition":[10,20],"Speed":100,"Acceleration":500}}
```

IO 输出 / 输入读取：

```json
{"Func":"ExecCmd","CmdID":"SetIOOutput","Param":{"IOGuid":"IO-OUT-LED0","Level":true}}
{"Func":"ExecCmd","CmdID":"GetIOInput","Param":{"IOGuid":"IO-IN-KEY0"}}
```

真机 IO 点位 GUID（LED/KEY/压力）见 `RTOSDevControlModule_platform.cpp` 顶部宏；逻辑轴与卡 GUID 在 `buildModule()` 的电气配置中维护。

### 5.5 系统配置指令（1 条诊断 + 可选 3 条运行期配置，默认关闭）

硬件形态与通信方式由**项目配置在装配期**决定（见 `DeviceControlModule/config/`），设备控制指令只是到达统一接口：

- `QueryElectricalTopology`：返回当前 `CardCount/DeviceCount/VisionCount`，任何形态都注册。
- `RegisterMotionCard` / `RegisterDevice` / `RegisterVision`：运行期增量装配通道，**默认不注册**；仅当项目配置显式打开 `PROJECT_PART_ENABLE_RUNTIME_HW_CONFIG`（构建参数 `-DRTOSDEV_RUNTIME_HW_CONFIG=ON`）时才注册。
- 这 3 条只带 `CardGuid/CardName/CardType` + 每轴 `AxisGuid{i}/AxisAlias{i}/AxisIndex{i}`（设备、视觉同构），**不含任何总线维度**；卡走哪条通信方式由项目接线表在装配期选定。

注册成功后自动重建逻辑轴绑定表，新轴立即可被 G5 业务指令寻址；同时经回调对象广播 `ConfigChanged` 事件。

> 前提：该型号的硬件接口实现必须已注册。未在接线表里逐台声明的卡，运行期增量装配会沿用同型号在项目配置中声明的通信方式；型号完全没有对应接线声明时返回明确错误"型号接口未注册或初始化失败"。
>
> 真机通信方式：接线表里 `BusKind::Ethercat` 的卡走 ESC 过程映像（把 `RTOSDevControlModule_platform.cpp` 的 `busWrite/busRead` 换成过程映像访问即可），`BusKind::Parallel` 的卡走 FMC 寄存器窗口，`BusKind::BoardDirect` 的板级脉冲卡由定时器直驱；开关关闭时对应实现连同传输层代码都不会编进产物。

### 5.6 可扩展性：换卡 / 加设备 / 扩展回调的标准做法

框架把"用什么芯片"和"命令怎么执行"彻底解耦，分三层注册点：

1. **三个驱动工厂对象内建接口注册表**：`MotionCardDriverFactory` / `DeviceDriverFactory` / `VisionDriverFactory` 各有 `registerInterface(type, maker)`。换新运控卡或新增一种设备，只需实现对应 `IMotionCardInterface` / `IDeviceInterface` / `IVisionInterface` 并注册一次，命令层与工厂代码不变。C++ 侧也可直接调模块入口 `module->registerMotionInterface(...)`。
2. **装配即注册**：接口实现就绪后，把这张卡写进项目接线表（`DeviceControlModule/config/project_wiring.hpp`）并在装配期由 `registerWiringInterfaces()` 登记，电气管理器经工厂创建驱动并接入查询入口，无需运行期下发配置。需要运行期增量装配时，再显式打开 `PROJECT_PART_ENABLE_RUNTIME_HW_CONFIG`。
3. **设备控制指令回调对象可被任意设备扩展**：`DevControlCallbackHub` 是一个具体的类，任何设备实现 `IDevControlCallback::onEvent(topic, payloadJson)` 后 `module->attachCallback(cb[, topicFilter])` 即可接入；可注册多个设备（一次事件广播给全部订阅者），可用主题过滤只接收自己关心的事件，新增一类设备就等于扩展了一个新的事件出口，框架不需改动。

---

## 6. 常见问题

- 找不到头文件：第 2.1 节 include path 未配到「`RTOSDevControlModule` 目录本身」。
- 链接报 `operator new`/`__cxa_pure_virtual` 等缺失：确认工程已正确加入 C++ 运行时支持、源文件按 C++ 编译，且沿用现有 AC6 的 C++ 选项。
- 连不上端口：确认 `RTOSDEV_TcpStart(9000)` 返回 0、网卡 link up/DHCP 已就绪；raw API 在 tcpip 线程建监听，勿绕过 `tcpip_callback` 直接在本任务 `tcp_new`。
- 多逻辑轴：在 `RTOSDevControlModule_platform.cpp` 的 `ec.cards[].axes` 增加 `AxisInfo`，并保证逻辑轴 GUID 与上位机/电气配置一致。
- 报 `use of undeclared identifier 'ENOTSUP'` 或 `no type named 'mutex' in namespace 'std'`：Arm Compiler 6 的 libcxx 里 `<mutex>` 会经 `<system_error>` → `<__errc>` 引用 `ENOTSUP` / `ECANCELED` / `EOWNERDEAD` / `ENOTRECOVERABLE` 这几个 POSIX 扩展错误码，而 MDK 的 armlib `<errno.h>` 只有 C 标准的 `EDOM` / `EILSEQ` / `ERANGE`。框架已把并发保护收敛到 `CommonModule/os/os_mutex.h`（真机走 CMSIS-RTOS2，不再引 `<mutex>`）；自己新增的代码同理不要再引 `<mutex>` / `<thread>` / `<condition_variable>`。另请确认 `FreeRTOSConfig.h` 里 `configUSE_MUTEXES = 1`，否则 CMSIS-RTOS2 的 `osMutexNew` 建不出互斥量。
- 报 `exception handling disabled`：工程按 `-fno-exceptions` 编译，源码里不能出现 `try` / `catch` / `throw`。`DeviceControlModule/core/dev_control_cmd_executor.cpp` 已用 `__cpp_exceptions` 条件化：启用异常的主机构建保留 try/catch 转错误码，真机走同一套错误码返回路径。
