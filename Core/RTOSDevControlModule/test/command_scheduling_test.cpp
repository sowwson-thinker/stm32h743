// ============================================================================
// 命令执行分级 / 阻塞取件测试（纯内存，不创建 socket，沙箱可跑）
//
// 验证「改造关键」：
//   1) 分级：快命令（IO 读写、停轴、状态查询）在回调线程就地执行；
//      阻塞型运动命令（等待到位）不再就地执行，而是进入命令通道。
//   2) 取件方式：命令任务阻塞式从通道取件（runOnce），执行并回包。
//   3) 优先级约束：命令执行任务优先级低于运控卡通信任务（见 os_priority.h）。
// ============================================================================

#include <cstdint>
#include <cstdio>
#include <string>
#include <vector>

#include "CommonModule/json/mini_json.h"
#include "CommonModule/os/os_priority.h"
#include "DeviceControlModule/config/project_parts.hpp"
#include "MotionCardModule/platform/sim/host_platform_build.h"
#include "NetworkModule/frame/frame_codec.h"
#include "NetworkModule/object/comm_object.h"
#include "NetworkModule/scheduler/command_channel.h"

using namespace RTOSDevControlModule;

namespace {

int g_pass = 0;
bool g_failed = false;

void check(bool cond, const std::string& msg) {
    if (cond) { ++g_pass; std::printf("PASS: %s\n", msg.c_str()); }
    else { g_failed = true; std::printf("FAIL: %s\n", msg.c_str()); }
}

std::string makeFrame(const std::string& cmd, const std::string& param) {
    std::string payload =
        std::string("{\"Func\":\"ExecCmd\",\"CmdID\":\"") + cmd +
        "\",\"Param\":" + (param.empty() ? "{}" : param) + "}";
    return comm::FrameCodec::encode(payload);
}

// 取收集字节里最后一帧响应，判断 Success 与内层 Result
bool lastOk(const std::vector<uint8_t>& bytes) {
    comm::FrameCodec dec;
    std::string fr;
    if (!dec.feed(bytes.data(), bytes.size(), fr)) return false;
    bool ok = false;
    for (;;) {
        gf::Json env;
        if (gf::Json::parse(fr, env) && env.isObject()) {
            ok = env.getBool("Success", false);
        }
        if (!dec.next(fr)) break;
    }
    return ok;
}

}  // namespace

int main() {
    // ---- 优先级约束（编译期已 static_assert，这里再显式核对一遍）----
    check(static_cast<uint32_t>(os::TaskPrio::BusEthercat) == 48 &&
              static_cast<uint32_t>(os::TaskPrio::CmdExecute) <
                  static_cast<uint32_t>(os::TaskPrio::BusEthercat),
          "运控卡通信优先级最高(48)，命令任务严格低于它");

    auto module = host::makeVirtualModule();
    check(module != nullptr, "模块装配");

    // ---- 1) 命令分级判定 ----
    check(module->isBlockingCmd("SingleAxisAbsoluteMove"), "绝对定位 判定为阻塞");
    check(module->isBlockingCmd("SingleAxisRelativeMove"), "相对定位 判定为阻塞");
    check(module->isBlockingCmd("SingleAxisGoHome"), "回零 判定为阻塞");
    check(module->isBlockingCmd("TwoAxisLinearInterpolation"), "两轴插补 判定为阻塞");
    check(module->isBlockingCmd("WaitIOInput"), "等待输入电平 判定为阻塞");

    check(!module->isBlockingCmd("SingleAxisStop"), "停轴 判定为快命令（就地执行）");
    check(!module->isBlockingCmd("SingleAxisVelocityMove"), "连续运动 判定为快命令");
    check(!module->isBlockingCmd("SetIOOutput"), "IO输出 判定为快命令");
    check(!module->isBlockingCmd("GetIOInput"), "IO读取 判定为快命令");
    check(!module->isBlockingCmd("NotExistsCommand"), "未注册命令 判定为快命令(非阻塞)");

    // ---- 2) 分级执行语义：就地 vs 通道 ----
    std::vector<uint8_t> cap;
    comm::CommObject comm(module.get(),
        [&](const uint8_t* d, size_t n) { cap.insert(cap.end(), d, d + n); });
    sch::CommandChannel channel(16);
    channel.attach(module.get(), &comm);  // 接入分级钩子

    auto feed = [&](const std::string& cmd, const std::string& param) {
        std::string f = makeFrame(cmd, param);
        comm.onReceived(reinterpret_cast<const uint8_t*>(f.data()), f.size());
    };

    // 快命令：回调线程就地执行并回包，通道保持为空
    cap.clear();
    feed("GetIOInput", "{\"IOGuid\":\"IO-IN-0\"}");
    check(!cap.empty() && channel.pending() == 0,
          "快命令在回调线程就地回包，未进入命令通道");

    // 阻塞命令：回调线程不执行，进入通道；由命令任务取件执行后回包
    cap.clear();
    feed("SingleAxisAbsoluteMove",
         "{\"CommandParam\":{\"LogicAxis\":\"AXIS-Z-0001\",\"Speed\":100,"
         "\"Acceleration\":500,\"TargetPosition\":10}}");
    check(cap.empty(), "阻塞命令未在回调线程就地执行（不独占协议栈线程）");
    check(channel.pending() == 1, "阻塞命令进入命令通道等待命令任务");

    // 命令任务阻塞取件
    bool ran = channel.runOnce(os::kNoWait);
    check(ran, "命令任务取到阻塞命令");
    check(channel.pending() == 0, "通道已清空");
    check(!cap.empty() && lastOk(cap), "阻塞命令经命令任务执行并回包成功");

    // 无 CmdID 的外壳帧（Open）就地执行，不进入通道
    cap.clear();
    {
        std::string payload = "{\"Func\":\"Open\"}";
        std::string f = comm::FrameCodec::encode(payload);
        comm.onReceived(reinterpret_cast<const uint8_t*>(f.data()), f.size());
    }
    check(!cap.empty() && channel.pending() == 0, "Open 外壳就地执行，未进入通道");

    std::printf("\n分级/取件测试：%d 项通过%s。\n",
                g_pass, g_failed ? "，存在失败" : "，全部通过");
    return g_failed ? 1 : 0;
}
