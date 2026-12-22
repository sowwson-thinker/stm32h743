/**
 * @file    tcp_server.cpp
 * @brief   lwIP IPv4 TCP 服务端实现（C++）与 extern "C" 桥接。
 *
 * 依赖：lwIP socket API（LWIP_SOCKET=1、LWIP_NETCONN=1）、tcpip_init 已完成。
 * 约定：全部使用 lwip_ 前缀函数，因此不依赖 LWIP_COMPAT_SOCKETS 的取值，
 *       也不与 POSIX 的 close/socket 宏发生冲突。
 */
#include "tcp_server.hpp"
#include "tcp_server_c.h"

extern "C"
{
#include "lwip/sockets.h"
#include "lwip/err.h"
#include "lwip/ip_addr.h"
}

namespace
{

/* 静态存储期实例：零堆分配，默认构造为平凡初始化，不会产生启动期构造顺序问题 */
net::TcpServer g_tcp_server;

} // namespace

namespace net
{

TcpServer::~TcpServer()
{
    closeClient();
    closeServer();
}

bool TcpServer::listenOn(std::uint16_t port, std::uint8_t backlog)
{
    closeServer();

    server_fd_ = lwip_socket(AF_INET, SOCK_STREAM, IPPROTO_TCP);
    if (server_fd_ < 0)
    {
        server_fd_ = -1;
        return false;
    }

    /* 端口复用属尽力而为：LWIP_SO_REUSE 默认关闭时该调用无效，忽略返回值即可 */
    int reuse = 1;
    (void)lwip_setsockopt(server_fd_, SOL_SOCKET, SO_REUSEADDR,
                          &reuse, static_cast<socklen_t>(sizeof(reuse)));

    sockaddr_in local{};
    local.sin_family      = AF_INET;
    local.sin_port        = lwip_htons(port);
    local.sin_addr.s_addr = 0U;                     /* 等价 INADDR_ANY：接受任意网段接入 */

    if (lwip_bind(server_fd_, reinterpret_cast<const sockaddr*>(&local),
                  static_cast<socklen_t>(sizeof(local))) != 0)
    {
        closeServer();
        return false;
    }

    if (lwip_listen(server_fd_, static_cast<int>(backlog)) != 0)
    {
        closeServer();
        return false;
    }

    return true;
}

int TcpServer::acceptClient()
{
    if (server_fd_ < 0)
    {
        return -1;
    }

    closeClient();                                  /* 复用实例前先清掉旧连接 */

    sockaddr_in remote{};
    socklen_t   remote_length = static_cast<socklen_t>(sizeof(remote));

    const int fd = lwip_accept(server_fd_, reinterpret_cast<sockaddr*>(&remote), &remote_length);
    if (fd < 0)
    {
        return -1;
    }

    client_fd_ = fd;
    return fd;
}

int TcpServer::receive(std::uint8_t* buffer, std::size_t capacity)
{
    if ((client_fd_ < 0) || (buffer == nullptr) || (capacity == 0U))
    {
        return -1;
    }

    const ssize_t received = lwip_recv(client_fd_, buffer, capacity, 0);
    return static_cast<int>(received);
}

bool TcpServer::sendAll(const std::uint8_t* buffer, std::size_t length)
{
    if ((client_fd_ < 0) || (buffer == nullptr))
    {
        return false;
    }

    std::size_t sent = 0U;
    while (sent < length)
    {
        const ssize_t written = lwip_send(client_fd_, buffer + sent, length - sent, 0);
        if (written <= 0)
        {
            return false;
        }
        sent += static_cast<std::size_t>(written);
    }

    return true;
}

void TcpServer::closeClient()
{
    if (client_fd_ >= 0)
    {
        (void)lwip_close(client_fd_);
        client_fd_ = -1;
    }
}

void TcpServer::closeServer()
{
    if (server_fd_ >= 0)
    {
        (void)lwip_close(server_fd_);
        server_fd_ = -1;
    }
}

} // namespace net

/* ------------------------------------------------------------------ */
/* C 桥接层：C 与 C++ 的唯一边界，函数名与 tcp_server_c.h 一一对应        */
/* ------------------------------------------------------------------ */

extern "C"
{

int TcpServer_Open(uint16_t port)
{
    const bool ok = g_tcp_server.listenOn(port,
                                          static_cast<std::uint8_t>(TCP_SERVER_BACKLOG));
    return ok ? 0 : -1;
}

int TcpServer_Accept(void)
{
    return (g_tcp_server.acceptClient() >= 0) ? 0 : -1;
}

int TcpServer_Receive(uint8_t* buffer, uint32_t capacity)
{
    return g_tcp_server.receive(buffer, static_cast<std::size_t>(capacity));
}

int TcpServer_Send(const uint8_t* buffer, uint32_t length)
{
    return g_tcp_server.sendAll(buffer, static_cast<std::size_t>(length)) ? 0 : -1;
}

void TcpServer_CloseClient(void)
{
    g_tcp_server.closeClient();
}

void TcpServer_Close(void)
{
    g_tcp_server.closeServer();
}

} /* extern "C" */
