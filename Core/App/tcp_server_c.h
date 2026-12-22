/**
 * @file    tcp_server_c.h
 * @brief   TCP 服务端的 C 桥接接口：供 app_task_tcp.c 等 C 文件调用。
 *
 * 实现在 tcp_server.cpp 内以 extern "C" 导出，C 与 C++ 的唯一边界就是本头文件。
 * RTOS 调用（osDelay 等）留在 C 侧，C++ 侧不直接依赖 FreeRTOS API。
 */
#ifndef TCP_SERVER_C_H
#define TCP_SERVER_C_H

#include <stdint.h>

#ifdef __cplusplus
extern "C" {
#endif

/* 服务端监听端口（主机字节序），PC 侧按此端口连入 */
#ifndef TCP_SERVER_PORT
#define TCP_SERVER_PORT    5000U
#endif

/* 允许同时排队的未接入连接数 */
#ifndef TCP_SERVER_BACKLOG
#define TCP_SERVER_BACKLOG 4
#endif

/**
 * @brief 创建 socket 并绑定监听。port 为主机字节序。
 * @return 0 成功；负值失败（socket 创建或 bind/listen 出错）。
 */
int TcpServer_Open(uint16_t port);

/**
 * @brief 阻塞等待一个客户端接入（内部已完成上一连接的清理）。
 * @return 0 成功；负值失败。
 */
int TcpServer_Accept(void);

/**
 * @brief 阻塞接收数据。
 * @param buffer   接收缓冲
 * @param capacity 缓冲容量
 * @return 实际字节数；0 表示对端已关闭；负值表示出错。
 */
int TcpServer_Receive(uint8_t *buffer, uint32_t capacity);

/**
 * @brief 发送指定长度数据。
 * @return 0 成功；负值失败。
 */
int TcpServer_Send(const uint8_t *buffer, uint32_t length);

/** @brief 关闭当前客户端连接（服务端仍在监听）。 */
void TcpServer_CloseClient(void);

/** @brief 关闭服务端（含当前连接）。 */
void TcpServer_Close(void);

#ifdef __cplusplus
}
#endif

#endif /* TCP_SERVER_C_H */
