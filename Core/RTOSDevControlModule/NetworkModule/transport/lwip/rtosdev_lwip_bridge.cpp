// ============================================================================
// STM32 / LwIP raw/callback TCP 桥接实现（执行分级 + 阻塞取件）
//
// 分级：recv 回调（tcpip 线程）对每一帧先问一次"是否阻塞型运动命令"。
//   快命令   -> 就地执行 + 回包（本线程）                —— 急停等不受命令任务影响
//   阻塞命令 -> 投命令通道，立即返回                    —— 不独占协议栈线程
// 取件：命令任务阻塞式 osMessageQueueGet，取到即执行；回包经发送队列 + tcpip_callback
//       交回 tcpip 线程写出（tcp_write 只能在协议栈线程调用）。
// ============================================================================
#include "NetworkModule/transport/lwip/rtosdev_lwip_bridge.h"

#include <cstring>
#include <memory>
#include <new>
#include <string>

#include "lwip/api.h"
#include "lwip/tcp.h"
#include "lwip/pbuf.h"
#include "lwip/tcpip.h"  // tcpip_callback / tcpip_callback_fn（NO_SYS=0 时声明）

#include "CommonModule/os/os_diag.h"
#include "CommonModule/os/os_message_queue.h"
#include "CommonModule/os/os_priority.h"
#include "DeviceControlModule/app/dev_control_module_mng.h"
#include "NetworkModule/object/comm_object.h"
#include "NetworkModule/scheduler/command_channel.h"

// 由平台装配文件（rtosdev_stm32_platform.cpp）实现：返回已 init 的模块单例。
// 必须与定义同用 C 链接：定义处写的是 extern "C"，此处漏写会按 C++ 名字改编
// （_Z25RtosDevPlatform_GetModulev），链接期报 L6218E Undefined symbol。
extern "C" RTOSDevControlModule::app::DevControlModuleMng* RtosDevPlatform_GetModule(void);

namespace {

using RTOSDevControlModule::comm::CommObject;
using RTOSDevControlModule::os::MessageQueue;
using RTOSDevControlModule::sch::CommandChannel;

RTOSDevControlModule::app::DevControlModuleMng* s_module = nullptr;
CommandChannel* g_channel = nullptr;   // 阻塞命令通道（命令任务取件）
MessageQueue* g_txQueue = nullptr;     // 待发字节队列（命令任务 -> tcpip 线程）
tcp_pcb* s_listenPcb = nullptr;
uint16_t g_rtosdev_tcp_port = 9000;

void drainTx(void* /*arg*/);  // 在 tcpip 线程把待发字节写出

// ---------------------------------------------------------------------------
// 连接上下文：持有通讯对象与发送 pcb，用引用计数保证"在途命令/待发字节"
// 期间对象不被释放（连接可能先于命令任务处理完而关闭）。
// ---------------------------------------------------------------------------
struct LinkCtx {
    explicit LinkCtx(RTOSDevControlModule::app::DevControlModuleMng* mod) {
        comm.reset(new (std::nothrow) CommObject(
            mod, [this](const uint8_t* d, size_t n) { enqueueSend(d, n); }));
        // 接入分级：阻塞型运动命令不再就地执行，改为投命令通道
        if (comm && g_channel) g_channel->attach(mod, comm.get());
    }

    void retain() { refs_.fetch_add(1, std::memory_order_relaxed); }
    void release() {
        if (refs_.fetch_sub(1, std::memory_order_acq_rel) == 1) delete this;
    }

    void enqueueSend(const uint8_t* d, size_t n);

    tcp_pcb* pcb = nullptr;
    bool closed = false;
    std::unique_ptr<CommObject> comm;
    std::atomic<int> refs_{1};  // 连接本身持有一份
};

struct SendReq {
    LinkCtx* ctx;
    std::string bytes;
};

// 发送下沉：把待发字节投发送队列，并唤醒 tcpip 线程写出。
// 可从任意任务（tcpip 线程 / 命令任务）安全调用。
void LinkCtx::enqueueSend(const uint8_t* d, size_t n) {
    if (closed || !g_txQueue) return;
    auto* req = new (std::nothrow)
        SendReq{this, std::string(reinterpret_cast<const char*>(d), n)};
    if (!req) return;
    retain();
    if (!g_txQueue->put(req, RTOSDevControlModule::os::kNoWait)) {
        release();
        delete req;
        return;
    }
    tcpip_callback(drainTx, nullptr);
}

// 在 tcpip 线程内把一批待发字节写出去（tcp_write 只能在此线程调用）。
void drainTx(void* /*arg*/) {
    void* m = nullptr;
    while (g_txQueue && g_txQueue->get(m, RTOSDevControlModule::os::kNoWait)) {
        SendReq* req = static_cast<SendReq*>(m);
        LinkCtx* ctx = req->ctx;
        if (ctx && ctx->pcb && !ctx->closed) {
            const std::string& d = req->bytes;
            size_t off = 0;
            while (off < d.size()) {
                size_t chunk = d.size() - off;
                if (chunk > 1024) chunk = 1024;
                err_t e = tcp_write(ctx->pcb, d.data() + off,
                                    static_cast<u16_t>(chunk), TCP_WRITE_FLAG_COPY);
                if (e == ERR_MEM) {
                    tcp_output(ctx->pcb);
                    continue;
                }
                if (e != ERR_OK) break;
                off += chunk;
            }
            tcp_output(ctx->pcb);
        }
        delete req;
        if (ctx) ctx->release();
    }
}

err_t onAccept(void* arg, tcp_pcb* newpcb, err_t err);
err_t onRecv(void* arg, tcp_pcb* tpcb, pbuf* p, err_t err);
void onErr(void* arg, err_t err);
err_t onSent(void* arg, tcp_pcb* tpcb, u16_t len);
err_t onPoll(void* arg, tcp_pcb* tpcb);

void doListen(void* /*arg*/) {
    if (s_listenPcb) return;
    tcp_pcb* pcb = tcp_new();
    if (!pcb) {
        RTOSDEV_DIAG("[INIT] tcp listen FAILED: tcp_new null\n");
        return;
    }
    ip_set_option(pcb, SOF_REUSEADDR);
    err_t err = tcp_bind(pcb, IP_ADDR_ANY, g_rtosdev_tcp_port);
    if (err != ERR_OK) {
        tcp_close(pcb);
        RTOSDEV_DIAG("[INIT] tcp listen FAILED: bind port=%u err=%d\n",
                     static_cast<unsigned>(g_rtosdev_tcp_port), static_cast<int>(err));
        return;
    }
    tcp_pcb* listen = tcp_listen(pcb);
    if (!listen) {
        tcp_close(pcb);
        RTOSDEV_DIAG("[INIT] tcp listen FAILED: tcp_listen null port=%u\n",
                     static_cast<unsigned>(g_rtosdev_tcp_port));
        return;
    }
    tcp_arg(listen, nullptr);
    tcp_accept(listen, onAccept);
    s_listenPcb = listen;
    RTOSDEV_DIAG("[INIT] tcp listen OK: port=%u\n",
                 static_cast<unsigned>(g_rtosdev_tcp_port));
}

err_t onAccept(void* /*arg*/, tcp_pcb* newpcb, err_t err) {
    if (err != ERR_OK || !newpcb) return ERR_VAL;
    auto* ctx = new (std::nothrow) LinkCtx(s_module);
    if (!ctx) return ERR_MEM;
    ctx->pcb = newpcb;
    tcp_arg(newpcb, ctx);
    tcp_recv(newpcb, onRecv);
    tcp_err(newpcb, onErr);
    tcp_sent(newpcb, onSent);
    tcp_poll(newpcb, onPoll, 4);
    RTOSDEV_DIAG("[NET] client accepted\n");
    return ERR_OK;
}

err_t onRecv(void* arg, tcp_pcb* tpcb, pbuf* p, err_t err) {
    LinkCtx* ctx = static_cast<LinkCtx*>(arg);
    if (err != ERR_OK) {
        if (p) pbuf_free(p);
        return ERR_OK;
    }
    if (!p) {
        // 对方关闭：解绑回调并关闭 pcb，释放连接持有的引用
        if (ctx) {
            tcp_arg(tpcb, nullptr);
            tcp_recv(tpcb, nullptr);
            tcp_err(tpcb, nullptr);
            tcp_sent(tpcb, nullptr);
            tcp_poll(tpcb, nullptr, 0);
            tcp_close(tpcb);
            ctx->pcb = nullptr;
            ctx->closed = true;
            ctx->release();
            RTOSDEV_DIAG("[NET] client disconnected\n");
        }
        return ERR_OK;
    }
    if (ctx && ctx->comm) {
        // 分帧 + 分级在 CommObject 内完成（阻塞命令被投命令通道）
        for (pbuf* q = p; q != nullptr; q = q->next) {
            ctx->comm->onReceived(static_cast<const uint8_t*>(q->payload), q->len);
        }
    }
    tcp_recved(tpcb, p->tot_len);
    pbuf_free(p);
    return ERR_OK;
}

void onErr(void* arg, err_t /*err*/) {
    // pcb 已被 LwIP 回收，标记失效并释放连接持有的引用
    LinkCtx* ctx = static_cast<LinkCtx*>(arg);
    if (ctx) {
        ctx->pcb = nullptr;
        ctx->closed = true;
        ctx->release();
        RTOSDEV_DIAG("[NET] connection error\n");
    }
}

err_t onSent(void* /*arg*/, tcp_pcb* /*tpcb*/, u16_t /*len*/) { return ERR_OK; }
err_t onPoll(void* /*arg*/, tcp_pcb* /*tpcb*/) { return ERR_OK; }

}  // namespace

// ---------------------------------------------------------------------------
// 对外 C 接口
// ---------------------------------------------------------------------------
extern "C" int RTOSDEV_Init(void) {
    if (!g_txQueue) g_txQueue = new (std::nothrow) MessageQueue(32);
    if (!g_channel) g_channel = new (std::nothrow) CommandChannel(16);
    RTOSDEV_DIAG("[INIT] rtosdev: txQueue=%s channel=%s\n",
                 g_txQueue ? "ok" : "NULL", g_channel ? "ok" : "NULL");
    if (s_module) {
        RTOSDEV_DIAG("[INIT] rtosdev: module already initialized, reuse\n");
        return 0;
    }
    s_module = RtosDevPlatform_GetModule();
    RTOSDEV_DIAG("[INIT] rtosdev: platform module=%s\n", s_module ? "ok" : "NULL");
    return s_module ? 0 : -1;
}

extern "C" int RTOSDEV_TcpStart(uint16_t port) {
    g_rtosdev_tcp_port = port;
    RTOSDEV_DIAG("[INIT] tcp start requested: port=%u\n", static_cast<unsigned>(port));
    if (RTOSDEV_Init() != 0) {
        RTOSDEV_DIAG("[INIT] tcp start FAILED: rtosdev init not ok\n");
        return -1;
    }
    // 在 tcpip 线程上下文创建监听 pcb（raw API 线程安全要求）
    err_t e = tcpip_callback(doListen, nullptr);
    RTOSDEV_DIAG("[INIT] tcp start: tcpip_callback ret=%d\n", static_cast<int>(e));
    return e == ERR_OK ? 0 : -1;
}

// 命令任务：阻塞取件 -> 执行阻塞型运动命令 -> 回包（经 sink 投 tcpip 线程）
extern "C" void RTOSDEV_CommandTask(void* argument) {
    (void)argument;
    if (!g_channel) return;
    for (;;) {
        if (!g_channel->runOnce(RTOSDevControlModule::os::kWaitForever)) {
            osDelay(1);  // 理论上永久等待不会返回；防御性让出
        }
    }
}

extern "C" int RTOSDEV_CommandTaskStart(uint32_t prio) {
    if (RTOSDEV_Init() != 0) return -1;
    osThreadAttr_t attr{};
    attr.name = "CmdExecuteTask";
    attr.stack_size = RTOSDevControlModule::os::TaskStack::kCmdExecute;
    attr.priority = static_cast<osPriority_t>(prio);
    osThreadId_t t = osThreadNew(RTOSDEV_CommandTask, nullptr, &attr);
    RTOSDEV_DIAG("[INIT] cmd task start: name=%s prio=%u stack=%u ret=%s\n",
                 attr.name, static_cast<unsigned>(prio),
                 static_cast<unsigned>(attr.stack_size), t ? "ok" : "NULL");
    return t ? 0 : -1;
}

extern "C" void RTOSDEV_TcpPoll(void) {
    // 命令执行已由独立命令任务承担；保留用于维护任务做其它轮询。
}
