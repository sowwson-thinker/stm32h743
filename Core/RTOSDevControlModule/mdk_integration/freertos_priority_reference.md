# 真机任务优先级接线参考（stm32h743）

> 目标：**与运控卡通信的任务优先级最高**；等待型运动命令移到独立命令任务后，
> 它的优先级必须低于运控卡通信任务，避免抢占总线周期造成 EtherCAT 抖动。
> 数值口径 CMSIS-RTOS2（值越大优先级越高，`configMAX_PRIORITIES=56`）；
> 集中定义见 `CommonModule/os/os_priority.h`（`os::TaskPrio`），编译期由
> `static_assert` 把住"命令任务 < 总线任务"。

## 一、任务/线程优先级总表

| 逻辑任务 | CMSIS 优先级 | 值 | 职责 |
|---|---|---|---|
| **EcatServiceTask** | osPriorityRealtime | **48** | 运控卡 EtherCAT 通信，**最高，不可被抢占** |
| PressureControl | osPriorityHigh | 40 | 压力闭环 |
| TcpCommandTask | osPriorityAboveNormal | 32 | 初始化 + 监听 + 启动命令任务 + 维护（不做收发） |
| LwIP tcpip 线程 | osPriorityAboveNormal | 32 | 收包/回包；快命令与急停**就地执行** |
| **CmdExecuteTask** | osPriorityNormal | **24** | 阻塞取件执行**阻塞型运动命令** |
| defaultTask | osPriorityBelowNormal | 16 | 空闲/杂项 |
| LogTask | osPriorityLow7 | 15 | 日志 |
| HealthTask | osPriorityLow | 8 | 健康检查 |

约束链：`EcatServiceTask(48) > tcpip(32) >= CmdExecuteTask(24)`。

## 二、freertos.c 属性表填写

在 `Core/Src/freertos.c` 的 `osThreadNew(...)` 段，把线程属性按上表填写。
新增命令任务（或由 `RTOSDEV_CommandTaskStart` 在桥接内创建，二选一）：

```c
/* 运控卡通信：最高优先级（保持原样，不要改动） */
const osThreadAttr_t EcatServiceTask_attributes = {
  .name = "EcatServiceTask",
  .stack_size = 1024 * 4,
  .priority = (osPriority_t) osPriorityRealtime,   // 48
};

/* 命令执行任务：阻塞取件执行阻塞型运动命令，严格低于运控卡通信任务 */
const osThreadAttr_t CmdExecuteTask_attributes = {
  .name = "CmdExecuteTask",
  .stack_size = 4096 * 4,
  .priority = (osPriority_t) osPriorityNormal,     // 24 = RTOSDEV_PRIO_CMD_EXECUTE
};

/* TcpCommandTask 保持 osPriorityAboveNormal，只做初始化与维护 */
```

## 三、lwipopts.h 调整

`LWIP/Target/lwipopts.h` 里把协议栈线程优先级对齐到「高于命令任务、低于总线任务」：

```c
/* 原值 24（osPriorityNormal）；提高到 32（osPriorityAboveNormal）：
   保证收包/回包与快命令(含急停)优先于命令任务执行。 */
#define TCPIP_THREAD_PRIO 32
```

> 若你的网络栈已在 24 下稳定运行、且对改动敏感，可先保持 24 不动：
> 此时 tcpip(24) 与 CmdExecuteTask(24) 同级，命令任务仍严格低于 EcatServiceTask，
> 运控卡通信不受影响；把命令任务下调到更低值（如 osPriorityBelowNormal）同样安全。

## 四、接线检查清单

1. `EcatServiceTask = osPriorityRealtime`，且任何任务优先级 `< 48`。
2. 命令任务在 `RTOSDEV_CommandTaskStart(RTOSDEV_PRIO_CMD_EXECUTE)` 中创建，值 24。
3. 命令任务平时阻塞在 `osMessageQueueGet` 上，不占 CPU（不要在循环里用 `osDelay` 轮询取件）。
4. 快命令（IO 读写、状态查询、停轴/急停）仍在 tcpip 线程就地执行，急停到达性不受命令任务影响。
5. 观察 `alloc_gate` 计数（接收分配闸门）：运动命令执行期间若持续增长，说明协议栈仍被堵，需检查是否误把快命令也投了通道。
