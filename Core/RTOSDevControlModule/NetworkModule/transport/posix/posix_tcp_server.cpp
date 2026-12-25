#include "NetworkModule/transport/posix/posix_tcp_server.h"

#include <arpa/inet.h>
#include <netinet/in.h>
#include <netinet/tcp.h>
#include <sys/socket.h>
#include <unistd.h>

#include <cstring>

namespace RTOSDevControlModule {
namespace comm {

void PosixTcpLink::send(const uint8_t* data, size_t len) {
    size_t off = 0;
    while (off < len) {
        ssize_t n = ::send(fd_, data + off, len - off, 0);
        if (n <= 0) break;
        off += static_cast<size_t>(n);
    }
}

PosixTcpServer::PosixTcpServer(int port, OnConnect onConnect)
    : port_(port), onConnect_(std::move(onConnect)) {}

PosixTcpServer::~PosixTcpServer() { stop(); }

bool PosixTcpServer::start() {
    listenFd_ = ::socket(AF_INET, SOCK_STREAM, 0);
    if (listenFd_ < 0) return false;

    int yes = 1;
    ::setsockopt(listenFd_, SOL_SOCKET, SO_REUSEADDR, &yes, sizeof(yes));

    sockaddr_in addr{};
    addr.sin_family = AF_INET;
    addr.sin_addr.s_addr = htonl(INADDR_ANY);
    addr.sin_port = htons(static_cast<uint16_t>(port_));
    if (::bind(listenFd_, reinterpret_cast<sockaddr*>(&addr), sizeof(addr)) < 0) {
        ::close(listenFd_);
        listenFd_ = -1;
        return false;
    }
    if (::listen(listenFd_, 4) < 0) {
        ::close(listenFd_);
        listenFd_ = -1;
        return false;
    }

    running_.store(true);
    acceptThread_ = std::thread([this] { acceptLoop(); });
    return true;
}

void PosixTcpServer::stop() {
    if (!running_.exchange(false)) return;
    if (listenFd_ >= 0) {
        ::shutdown(listenFd_, SHUT_RDWR);
        ::close(listenFd_);
        listenFd_ = -1;
    }
    if (acceptThread_.joinable()) acceptThread_.join();
}

void PosixTcpServer::acceptLoop() {
    while (running_.load()) {
        sockaddr_in cli{};
        socklen_t clilen = sizeof(cli);
        int fd = ::accept(listenFd_, reinterpret_cast<sockaddr*>(&cli), &clilen);
        if (fd < 0) {
            if (!running_.load()) break;
            continue;
        }
        int one = 1;
        ::setsockopt(fd, IPPROTO_TCP, TCP_NODELAY, &one, sizeof(one));
        clientLoop(fd);
        ::close(fd);
    }
}

void PosixTcpServer::clientLoop(int fd) {
    PosixTcpLink link(fd);
    LinkHandler handler;
    if (onConnect_) handler = onConnect_(link);
    if (!handler) return;

    uint8_t buf[2048];
    while (running_.load()) {
        ssize_t n = ::recv(fd, buf, sizeof(buf), 0);
        if (n <= 0) break;
        handler(buf, static_cast<size_t>(n));
    }
}

}  // namespace comm
}  // namespace RTOSDevControlModule
