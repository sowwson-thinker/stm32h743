#pragma once

// ============================================================================
// 初始化诊断打印 —— 主机(POSIX)与真机(STM32/LwIP)共用
//
// 目的：把「初始化关键部位」的每一步结果打到串口 / 标准输出，用于上电自检时
// 逐条核对是否初始化成功。打印顺序即装配顺序，任一环节失败都能一眼定位：
//   [INIT] 平台类型注册 -> 接线表解析 -> 工厂接口解析 -> 电气装配
//          -> 驱动对象生成 -> 逻辑轴绑定 -> 指令 / 绑定器注册 -> 传输层启动
//
// 编译期开关：RTOSDEV_DIAG_INIT_LOG
//   1（默认）= 打开；0 = 关闭，宏展开为空，零开销、也不会产生未使用变量告警。
//
// 真机把字符经 fputc 重定向到 USART1（见 Core/Src/usart.c），主机直接打到
// stdout；两端同一套行格式，便于对照。
//
// 用法约定：
//   * size_t 一律显式转 unsigned int 后用 %u（避免各平台 %zu 支持差异）；
//   * 格式串与实参类型必须严格匹配（真机 armclang、主机 -Wall -Wextra -Werror）；
//   * 每个 printf 参数都不能是被丢弃的求值表达式（关闭诊断时整个表达式消失），
//     因此只打印已存在的变量 / 成员，不引入「仅诊断使用」的新变量。
// ============================================================================

#ifndef RTOSDEV_DIAG_INIT_LOG
#    define RTOSDEV_DIAG_INIT_LOG 1
#endif

#if RTOSDEV_DIAG_INIT_LOG
#    include <cstdio>
#    define RTOSDEV_DIAG(...) std::printf(__VA_ARGS__)
#else
#    define RTOSDEV_DIAG(...) ((void)0)
#endif
