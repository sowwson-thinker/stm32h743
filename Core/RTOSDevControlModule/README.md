# RTOSDevControlModule —— 设备控制模块（C++17 / FreeRTOS + LwIP）

把设备控制模块的 C#「虚拟 RTOS」框架，按流程框图的对象关系重构为 **C++17**，并适配到 **FreeRTOS**：
TCP 接收上位机 JSON 命令 → 分帧/拆包 → 协议解析 → 执行 **G5 设备控制业务指令**
（逻辑轴 GUID + 轴绑定表）→ 落到运控卡/设备/视觉**驱动共同落点** → 回包。

- 命名空间统一为 `RTOSDevControlModule`，平台无关核心不绑定任何 OS / 芯片。
- 一套代码两种构建：**主机 POSIX 仿真**（零硬件依赖，可跑全链路自检）与 **STM32H743 真机**（FreeRTOS + LwIP raw/callback）。
- 零第三方依赖：自带轻量 JSON。

---

## 1. 分模块目录结构

代码按模块分目录、构建脚本按模块分库、Keil 工程按模块分 Group，三处同名同边界。

```text
RTOSDevControlModule/              ← 工程根 / 框架源码根（所有代码都在本目录内）
  DeviceControlModule/             ← ① 设备控制模块（G5 业务指令 + 电气管理 + 三工厂 + 装配入口）
    core/         指令执行器、插件管理、执行上下文、29 条业务指令 + 4 条系统配置指令
    electric/     模块电气管理、轴锁管理、驱动对象、设备控制指令回调对象
    factory/      运控卡 / 设备 / 视觉三个驱动工厂（内建接口注册表）
    app/          设备控制模块装配入口 DevControlModuleMng
    config/       项目配置：唯一开关源 + 接线表 + 装配期装配
  NetworkModule/                   ← ② TCP 通信与拆包模块
    frame/        分帧 FrameCodec（4 字节大端长度前缀，处理粘包/半包）
    protocol/     协议外壳 CommProtocol（Open/Close/ExecCmd）
    object/       通讯对象 CommObject（收字节 → 拆包 → 协议 → 派发 → 回包）
    scheduler/    命令通道 CommandChannel（执行分级 + 阻塞式取件）
    transport/posix/  主机 TCP 服务
    transport/lwip/   真机 LwIP raw/callback 传输（纯 C 接口）
  MotionCardModule/                ← ③ 运控卡底层硬件模块
    interface/    硬件接口抽象 + 板级类型注册表
    bus/          总线传输（EtherCAT / 并行总线）与装配期总线端口
    cia402/       CiA402 运控卡实现 + 对象字典软件模型
    platform/sim/   主机虚拟硬件与平台装配
    platform/stm32/ 真机板级硬件落点
  CommonModule/                    ← ④ 公共支撑
    json/         自带轻量 JSON
    param/        强类型指令参数/响应 + 参数绑定器（报文 JSON → 强类型 *Param 的唯一转换点；键值参数表仅供报文外壳使用）
    os/           时间抽象、任务优先级集中定义、阻塞消息队列（POSIX / FreeRTOS 条件编译）
  examples/        主机演示 / 自检程序
  test/            纯内存断言测试 + 命令分级测试
  docs/            代码流程说明、扩展指南、新增指令说明、实时性改造说明、MDK 集成说明
  mdk_integration/ Keil 分模块工程 + 真机任务接线参考（含任务优先级接线）
```

## 2. 主机端构建与自检（无需硬件）

```bash
cmake -S . -B build -G Ninja -DCMAKE_BUILD_TYPE=Debug
ninja -C build
./build/host_demo --selftest      # 默认；纯内存链路，不创建 socket
./build/memory_only_test          # 依配置 56~61 项断言
./build/command_scheduling_test   # 命令分级 / 阻塞取件（10+ 项）

# 项目形态可经构建参数覆盖（默认：EtherCAT 开、并行总线关、运行期配置指令关）
cmake -S . -B build -DRTOSDEV_BUS_PARALLEL=ON -DRTOSDEV_RUNTIME_HW_CONFIG=ON
./build/host_demo --serve 9000    # 启动真实 TCP 服务，等待上位机连接
```

编译开启 `-Wall -Wextra -Werror`，要求**零警告**；`ctest` 4/4 通过。
四个模块库 + 一个聚合目标：
`rtosdev_common` / `rtosdev_motioncard` / `rtosdev_network` / `rtosdev_devcontrol` → `rtosdev_all`。

## 3. 真机移植（STM32H743）与 Keil 分模块

见 `docs/MDK集成说明.md`。要点：

- 真机编同一份源码，另加两条 port 源文件：`NetworkModule/transport/lwip/rtosdev_lwip_bridge.cpp`、
  `MotionCardModule/platform/stm32/rtosdev_stm32_platform.cpp`。
- Keil 按模块分 4 个 Group（与上面目录一一对应）；`mdk_integration/MDK-ARM/RTOSDevControlModule.uvprojx`
  已按此分组生成好，include 路径、目标宏、项目配置开关都已配进去。
- 必须取消 Use MicroLIB（MicroLib 不含 C++ 标准库）。
- 在 TCP 命令任务里调用 `RTOSDEV_Init()`、`RTOSDEV_TcpStart(9000)`，再调
  `RTOSDEV_CommandTaskStart(RTOSDEV_PRIO_CMD_EXECUTE)` 启动阻塞取件的命令任务。

## 4. 协议

帧：`[4 字节大端长度][UTF-8 JSON]`。

请求：

```json
{"Func":"ExecCmd","CmdID":"SingleAxisAbsoluteMove",
 "Param":{"CommandParam":{"LogicAxis":"AXIS-Z-0001","Speed":100,
                          "Acceleration":500,"TargetPosition":88.8}}}
```

响应外壳：`{"Success":true,"ErrCode":0,"JsResult":"{\"Result\":\"0\",...}"}`。
`Func` 另支持 `Open` / `Close`；结果 JSON 固定含 `Result`（`"0"` 成功），失败带 `errorMsg`。

## 5. 业务指令（G5，29 条）

| 分组 | 指令 |
| --- | --- |
| 单轴 5 | SingleAxisAbsoluteMove / RelativeMove / GoHome / VelocityMove / Stop |
| 多轴 4 | TwoAxisLinearInterpolation、ThreeAxisLinearInterpolation、TwoAxisArcInterpolation、ThreeAxisArcInterpolation |
| 视觉 10 | VisionTrigger、VisionSwitchLight(ByConfigName)、VisionSwitchLightLevel(ByConfigName)、VisionInit、VisionAutoCalibExposure、VisionAutoCalibLightLevel、SearchMark、SearchMarkByPosition |
| IO 3 | SetIOOutput、GetIOInput、WaitIOInput |
| RFID 3 | ConnectRFID、ReadRFID、WriteRFID |
| CategoryA 4 | SingleAxisAbsoluteMoveA / RelativeMoveA / GoHomeA / StopA |

指令 ID、参数键名与 G5 保持一致；系统配置 4 条（1 条拓扑查询 + 3 条可选运行期配置指令）。

## 6. 扩展（对齐流程框图的工厂 + 配置 + 回调）

- **新增指令**：实现 `RTOSDevControlModule::core::IDevControlCmd`，在执行器对应 `registerXxxCommands()` 中显式注册；
  阻塞型命令把 `blocking()` 返回 `true`，即可自动走命令任务。
- **换新运控卡 / 新增设备或视觉**：实现对应硬件接口并 `registerInterface(type, maker)` 注册一次；
  硬件形态与通信方式写在项目配置（`DeviceControlModule/config/`），装配期自动加载。
- **设备控制指令回调对象**：任何设备实现 `electric::IDevControlCallback::onEvent(topic, payload)`
  后 `module->attachCallback(cb[, topicFilter])` 即可接入，可注册多个、可按主题订阅。
- **换通信方式只改项目配置**：卡走哪条总线写进接线表，由编译开关在装配期加载/裁剪；
  设备控制指令只落到统一接口，不带任何总线维度。
- **总线差异只压在最底层**：`DeviceControlModule/`、`NetworkModule/` 内不出现总线名与寄存器地址。

## 7. 硬件形态由项目配置决定（装配期装配 + 编译期裁剪）

| 位置 | 作用 |
| --- | --- |
| `DeviceControlModule/config/project_parts.hpp` | 唯一开关源：`PROJECT_PART_ENABLE_BUS_ETHERCAT` / `PROJECT_PART_ENABLE_BUS_PARALLEL` / `PROJECT_PART_ENABLE_RUNTIME_HW_CONFIG` → 派生 `project::EnableXxx` 常量，`static_assert` 拦住非法组合 |
| `DeviceControlModule/config/project_wiring.hpp` | 项目接线表（主机 / 真机两套形态）：每张卡的 `guid / name / type / bus / 节点号 / 窗口 / 脉冲当量` 与轴清单；条目按开关条件编译 |
| `DeviceControlModule/config/project_assembly.h` | 装配期：`buildWiringCfg()` 翻成整包电气配置，`registerWiringInterfaces()` 登记卡型号接口实现 |
| `MotionCardModule/bus/bus_factory.h` + `bus_transport.h` | 平台侧总线端口：按接线声明造传输对象，传输实现整块按开关条件编译 |

- **默认形态**：装配出 2 张卡（板级脉冲卡 + EtherCAT 卡）、1 设备、1 视觉；指令插件 30 条。
- **打开并行总线**：装配出 3 张卡；**打开运行期配置指令**：多注册 3 条 `Register*` 指令（插件 33 条）。
- **未逐台声明的卡做运行期增量装配时，沿用同型号在项目配置里声明的通信方式。**

## 8. 实时性：取件方式 / 分级 / 优先级上限

- **取件方式**：命令任务用阻塞式队列取件（`osMessageQueueGet` 永久等待），取件时延为任务切换级，不再"轮询 + 延时"。
- **分级**：快命令（IO 读写、状态查询、停轴/急停、`Open`/`Close`）在协议栈回调线程**就地执行**；
  阻塞型运动命令（绝对/相对定位、回零、插补、`WaitIOInput`）投命令通道，**不独占协议栈线程**。
- **优先级上限**：`CommonModule/os/os_priority.h` 集中定义，编译期 `static_assert` 把住约束。
  **运控卡通信任务 EcatServiceTask = osPriorityRealtime(48) 最高**；命令任务 = osPriorityNormal(24) 严格低于它。
- 真机接线（`freertos.c` / `lwipopts.h` 填写）见 `mdk_integration/freertos_priority_reference.md`；
  原理与代码位置见 `docs/实时性改造说明.md`。

> 命令路径仍不阻塞总线；真机建议由独立总线任务周期刷新过程映像，命令只读过程映像。
