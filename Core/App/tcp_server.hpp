/**
 * @file    tcp_server.hpp
 * @brief   基于 lwIP socket API 的最小 IPv4 TCP 服务端封装（C++）。
 *
 * 只提供 创建/绑定/监听/接入/收发/关闭 七种动作，不含帧解析、不含命令
 * 分发、不自建任务；接收到的数据原样交给调用方在自身任务中处理。
 *
 * 生命周期：必须在 tcpip_init() 执行之后、由单一所属任务使用；同一实例
 * 不得跨任务并发访问，也不得在收发进行中并发关闭。本类不分配应用堆，
 * 仅持有 lwIP 文件描述符。
 */
#pragma once

#include <cstddef>
#include <cstdint>

namespace net
{

/**
 * @brief 独占式 IPv4 TCP 服务端（不可复制、不可移动）。
 *
 * 默认构造不访问网络，仅在 listenOn() 时创建 socket；析构自动关闭。
 */
class TcpServer
{
public:
    TcpServer() = default;
    ~TcpServer();

    TcpServer(const TcpServer&)            = delete;
    TcpServer& operator=(const TcpServer&) = delete;

    /** 创建 socket 并绑定监听。port 为主机字节序；成功返回 true。 */
    bool listenOn(std::uint16_t port, std::uint8_t backlog);

    /** 阻塞等待一个客户端接入；成功返回客户端句柄（>=0），失败返回 -1。 */
    int acceptClient();

    /** 阻塞接收；返回实际字节数，0 表示对端已关闭，负值表示出错。 */
    int receive(std::uint8_t* buffer, std::size_t capacity);

    /** 循环发送直到全部写出；返回是否发送成功。 */
    bool sendAll(const std::uint8_t* buffer, std::size_t length);

    /** 关闭当前客户端连接，服务端仍在监听。 */
    void closeClient();

    /** 关闭服务端（含当前连接）。 */
    void closeServer();

    bool isListening() const noexcept { return server_fd_ >= 0; }
    bool hasClient()   const noexcept { return client_fd_ >= 0; }

private:
    int server_fd_{-1};
    int client_fd_{-1};
};

} // namespace net
