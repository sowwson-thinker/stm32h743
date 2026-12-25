#pragma once

// 通讯对象 —— 对应架构图最左侧蓝色八边形。
// 平台无关：只处理"收到的原始字节流 -> 分帧 -> 协议解析 -> 命令派发 -> 响应字节流"。
// POSIX 线程版与 LwIP raw/callback 版都把收到的数据喂给 onReceived()，
// 并通过 SendSink 回调把待发送字节交回具体传输层。

#include <cstdint>
#include <functional>
#include <string>

#include "NetworkModule/protocol/comm_protocol.h"
#include "NetworkModule/frame/frame_codec.h"

namespace RTOSDevControlModule {
namespace comm {

// 发送下沉：传输层（socket / tcp_write）实现，负责把完整字节发出。
// 注意：被延迟执行（命令任务）触发的发送也会走同一个 sink，因此真机实现
// 必须保证 sink 可从任意任务安全调用（如经 tcpip_callback 投回协议栈线程）。
using SendSink = std::function<void(const uint8_t* data, size_t len)>;

// 执行分级钩子：一帧已脱长度前缀的负载到达时先调用。
//   cmdId   —— 该帧的命令 ID（Open/Close 等无 CmdID 的帧为空）。
//   payload —— 完整负载（JSON 文本）。
// 返回 true 表示"已被接管"：调用方（通常是命令队列）会在别处执行并回包，
// 本对象不再同步处理；返回 false 表示就地同步执行。
using DeferHook = std::function<bool(const std::string& cmdId,
                                     const std::string& payload)>;

class CommObject {
public:
    CommObject(app::DevControlModuleMng* module, SendSink sink)
        : protocol_(module), sink_(std::move(sink)) {}

    /// 注入执行分级钩子（由传输层设置：阻塞命令投命令队列）。
    void setDeferHook(DeferHook hook) { defer_ = std::move(hook); }

    // 传输层收到任意长度数据时调用；解码器在内部保留状态，自动处理半包/粘包，
    // 同一缓冲中含多帧时会逐帧处理并逐帧回复。
    // 每帧先经分级钩子：阻塞型运动命令被移出本线程（协议栈回调线程），
    // 快命令（IO、状态查询、停轴/急停）在此就地执行，保住急停的到达性。
    void onReceived(const uint8_t* data, size_t len) {
        std::string frame;
        if (!decoder_.feed(data, len, frame)) return;
        for (;;) {
            consume(frame);
            if (!decoder_.next(frame)) break;
        }
    }

    // 供命令任务（另一个线程）执行并回包。此处直接复用同一 sink，
    // sink 的线程安全由传输层保证。
    void respondAsync(const std::string& payload) { respond(payload); }

private:
    void consume(const std::string& payload) {
        if (defer_) {
            std::string cmdId = CommProtocol::peekCmdId(payload);
            if (!cmdId.empty() && defer_(cmdId, payload)) return;  // 已被接管
        }
        respond(payload);
    }

    void respond(const std::string& payload) {
        std::string respPayload = protocol_.handlePayload(payload);
        std::string frame = FrameCodec::encode(respPayload);
        if (sink_) {
            sink_(reinterpret_cast<const uint8_t*>(frame.data()), frame.size());
        }
    }

    FrameCodec decoder_;
    CommProtocol protocol_;
    SendSink sink_;
    DeferHook defer_;
};

}  // namespace comm
}  // namespace RTOSDevControlModule
