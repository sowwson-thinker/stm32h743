#pragma once

// 分帧：4 字节大端长度前缀 + JSON 负载。对应原 C# 通讯层"先收长度再收包体"，
// 解决 TCP 粘包/半包。解析器为有状态对象，可逐字节/逐块喂入接收缓冲。

#include <cstdint>
#include <cstring>
#include <string>
#include <vector>

namespace RTOSDevControlModule {
namespace comm {

class FrameCodec {
public:
    static constexpr uint32_t kMaxPayload = 64u * 1024u;  // 单帧负载上限

    void reset() {
        buf_.clear();
        haveHeader_ = false;
        payloadNeed_ = 0;
    }

    // 追加喂入收到的字节；内部累积缓冲。若缓冲中已凑成完整一帧，
    // 通过 outFrame 输出其中一帧并返回 true，调用方可反复调用取出多帧；
    // 已消费字节从内部缓冲移除，残余半包保留等待下次喂入。
    bool feed(const uint8_t* data, size_t len, std::string& outFrame) {
        buf_.append(reinterpret_cast<const char*>(data), len);
        return tryPopFrame(outFrame);
    }

    // 不追加新数据，仅尝试从已累积的缓冲中再取出一帧（用于一次喂入多帧时循环取出）。
    bool next(std::string& outFrame) {
        return tryPopFrame(outFrame);
    }

    // 编码一帧（含长度前缀）
    static std::string encode(const std::string& payload) {
        uint32_t n = static_cast<uint32_t>(payload.size());
        std::string frame;
        frame.resize(4 + payload.size());
        frame[0] = static_cast<char>((n >> 24) & 0xFF);
        frame[1] = static_cast<char>((n >> 16) & 0xFF);
        frame[2] = static_cast<char>((n >> 8) & 0xFF);
        frame[3] = static_cast<char>(n & 0xFF);
        std::memcpy(&frame[4], payload.data(), payload.size());
        return frame;
    }

private:
    // 从 buf_ 头部解析一帧；成功则输出并移除该帧（含其长度前缀），残余保留。
    // 非法长度（0 或超限）时丢弃首字节并重新同步，避免持续报错卡死。
    bool tryPopFrame(std::string& outFrame) {
        while (buf_.size() >= 4) {
            uint32_t n = parseHeader(buf_.data());
            if (n == 0 || n > kMaxPayload) {
                buf_.erase(0, 1);  // 非法帧头，丢一字节重新同步
                continue;
            }
            if (buf_.size() < 4u + n) return false;  // 负载未收齐，等待更多数据
            outFrame.assign(buf_, 4, n);
            buf_.erase(0, 4u + n);
            return true;
        }
        return false;
    }

    static uint32_t parseHeader(const char* h) {
        return (static_cast<uint32_t>(static_cast<uint8_t>(h[0])) << 24) |
               (static_cast<uint32_t>(static_cast<uint8_t>(h[1])) << 16) |
               (static_cast<uint32_t>(static_cast<uint8_t>(h[2])) << 8) |
               (static_cast<uint32_t>(static_cast<uint8_t>(h[3])));
    }

    std::string buf_;
    bool haveHeader_ = false;  // 兼容保留，未使用
    uint32_t payloadNeed_ = 0; // 兼容保留，未使用
};

}  // namespace comm
}  // namespace RTOSDevControlModule
