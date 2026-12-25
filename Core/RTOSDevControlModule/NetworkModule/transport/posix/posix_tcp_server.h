#pragma once

// POSIX TCP 服务（主机端仿真/测试用）。
// 每条连接回调一次，给出该连接的接收注册函数；业务在回调内创建 CommObject，
// 使其收发在同一连接上闭环。STM32 端改用 port/stm32 的 LwIP raw/callback 接入。

#include <atomic>
#include <cstdint>
#include <functional>
#include <thread>

namespace RTOSDevControlModule {
namespace comm {

class PosixTcpLink {
public:
    PosixTcpLink(int fd) : fd_(fd) {}
    void send(const uint8_t* data, size_t len);
private:
    int fd_;
};

// 连接建立回调：业务侧在此创建 CommObject（sink 调 link.send），
// 并返回一个"接收处理函数"，服务线程收到字节即调用它。
using LinkHandler = std::function<void(const uint8_t* data, size_t len)>;
using OnConnect = std::function<LinkHandler(PosixTcpLink& link)>;

class PosixTcpServer {
public:
    PosixTcpServer(int port, OnConnect onConnect);
    ~PosixTcpServer();

    bool start();
    void stop();
    bool running() const { return running_.load(); }

private:
    void acceptLoop();
    void clientLoop(int fd);

    int port_;
    int listenFd_ = -1;
    std::atomic<bool> running_{false};
    std::thread acceptThread_;
    OnConnect onConnect_;
};

}  // namespace comm
}  // namespace RTOSDevControlModule
