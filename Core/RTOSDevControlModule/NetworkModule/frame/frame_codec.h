#pragma once

// 分帧（加固版）：4 字节魔数 + 4 字节大端长度前缀 + JSON 负载。
//
// ---------------------------------------------------------------------------
// 相较旧版（仅 4 字节长度前缀）改了什么、为什么
// ---------------------------------------------------------------------------
// 旧格式只有一个裸长度前缀，TCP 又是字节流，一旦流中出现任何错位
// （上位机把 UTF-8 字节数算成字符数、协议版本混用、半包发送中断、
//   收到非本协议探针报文……），紧接着的 4 个字节就会被当成帧长。
// 只要这个"伪长度"落在 [1, kMaxPayload]，旧解析器就进入"等待这么多字节
// 负载"的状态，把后续每一条真帧的字节统统吞进这个假帧里；表现是
// **该连接此后静默无响应**（不是报错，而是命令石沉大海），
// 且要等到伪长度被喂满才会吐出一个垃圾帧。
// 裸长度前缀本身不含任何可用于校验的信息，"长度是否超限"根本没法
// 区分"真帧头"和"错位后恰好凑出的伪帧头"，所以旧写法无法自愈。
//
// 加固做法：
//   1. 帧头最前面放 4 字节固定魔数；错位后必须连续 4 字节命中魔数才可能
//      被误认成帧头，概率极低；一旦不命中立刻丢 1 字节前移重同步，
//      几个字节内就能重新对齐，不会长时间吞数据。
//   2. 单帧负载上限由 64 KB 收紧到 8 KB。设备控制报文实测都在 1 KB 以内，
//      上限越小，伪长度能构成的"误吞窗口"越小、越早被当作非法头丢弃。
//   3. 帧头长度不足 8 字节时不判定，杜绝旧版"只喂 4 字节裸前缀就被当成
//      合法帧头进入等待"的情形。
//
// ---------------------------------------------------------------------------
// 帧格式
// ---------------------------------------------------------------------------
//   [0..4)  魔数 'R' 'T' 'O' 'S'  （0x52 0x54 0x4F 0x53）
//   [4..8)  大端 uint32 负载长度（不含帧头）
//   [8..)   UTF-8 JSON 负载
//
// 注意：这是线上协议，上位机必须用同一格式。PC 端脚本见
// PC联调/devctrl_client.py 的 encode_frame()，两端要一起升级。
//
// 解析器为有状态对象，可逐字节 / 逐块喂入接收缓冲。

#include <cstdint>
#include <cstring>
#include <string>
#include <vector>

namespace RTOSDevControlModule {
namespace comm {

class FrameCodec {
public:
    // 单帧负载上限（8 KB）。需要更大报文时改这里即可，两端保持一致。
    static constexpr uint32_t kMaxPayload = 8u * 1024u;

    // 魔数长度 与 帧头总长（魔数 + 长度前缀）。
    static constexpr size_t kMagicLen = 4;
    static constexpr size_t kHeaderLen = kMagicLen + 4u;  // == 8

    // 加固帧头魔数（逐字节比较，与小端/大端无关）。
    static constexpr uint8_t kMagic[kMagicLen] = {0x52, 0x54, 0x4F, 0x53};  // "RTOS"

    void reset() {
        buf_.clear();
    }

    // 追加喂入收到的字节；内部累积缓冲。若缓冲中已凑成完整一帧，
    // 通过 outFrame 输出其中一帧并返回 true，调用方可反复调用取出多帧；
    // 已消费字节从内部缓冲移除，残余半包保留等待下次喂入。
    bool feed(const uint8_t* data, size_t len, std::string& outFrame) {
        if (len != 0u && data != nullptr) {
            buf_.append(reinterpret_cast<const char*>(data), len);
        }
        return tryPopFrame(outFrame);
    }

    // 不追加新数据，仅尝试从已累积的缓冲中再取出一帧（用于一次喂入多帧时循环取出）。
    bool next(std::string& outFrame) {
        return tryPopFrame(outFrame);
    }

    // 编码一帧（魔数 + 长度前缀 + 负载）
    static std::string encode(const std::string& payload) {
        uint32_t n = static_cast<uint32_t>(payload.size());
        std::string frame;
        frame.resize(kHeaderLen + payload.size());
        std::memcpy(&frame[0], kMagic, kMagicLen);
        frame[kMagicLen + 0u] = static_cast<char>((n >> 24) & 0xFFu);
        frame[kMagicLen + 1u] = static_cast<char>((n >> 16) & 0xFFu);
        frame[kMagicLen + 2u] = static_cast<char>((n >> 8) & 0xFFu);
        frame[kMagicLen + 3u] = static_cast<char>(n & 0xFFu);
        if (!payload.empty()) {
            std::memcpy(&frame[kHeaderLen], payload.data(), payload.size());
        }
        return frame;
    }

private:
    // 从 buf_ 头部解析一帧；成功则输出并移除该帧（含帧头），残余保留。
    //   · 魔数不匹配 -> 错位，丢 1 字节前移重同步；
    //   · 长度非法（0 或超限）-> 同样丢 1 字节前移重同步；
    //   · 负载未收齐 -> 返回 false，保留等待（半包）。
    // 任何一个输入都不会让缓冲无限增长，头部总能在有限字节内被判非法。
    bool tryPopFrame(std::string& outFrame) {
        while (buf_.size() >= kHeaderLen) {
            const char* p = buf_.data();
            if (!magicMatches(p)) {
                buf_.erase(0, 1);  // 魔数不匹配：错位，前移一字节重新对齐
                continue;
            }
            uint32_t n = parseLen(p + kMagicLen);
            if (n == 0u || n > kMaxPayload) {
                buf_.erase(0, 1);  // 长度非法：同样前移一字节
                continue;
            }
            if (buf_.size() < kHeaderLen + n) {
                return false;      // 负载未收齐，等待后续字节
            }
            outFrame.assign(buf_, kHeaderLen, n);
            buf_.erase(0, kHeaderLen + n);
            return true;
        }
        return false;
    }

    static bool magicMatches(const char* p) {
        return std::memcmp(p, kMagic, kMagicLen) == 0;
    }

    static uint32_t parseLen(const char* h) {
        return (static_cast<uint32_t>(static_cast<uint8_t>(h[0])) << 24) |
               (static_cast<uint32_t>(static_cast<uint8_t>(h[1])) << 16) |
               (static_cast<uint32_t>(static_cast<uint8_t>(h[2])) << 8) |
               (static_cast<uint32_t>(static_cast<uint8_t>(h[3])));
    }

    std::string buf_;
};

}  // namespace comm
}  // namespace RTOSDevControlModule
