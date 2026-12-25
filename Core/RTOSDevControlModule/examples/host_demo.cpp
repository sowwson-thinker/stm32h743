// ============================================================================
// 主机端演示 / 自检
//   --selftest [默认]  纯内存链路自检（不创建 socket，沙箱可跑）：
//                      装配模块 -> 喂入业务指令帧 -> 断言 Result/响应
//   --serve <port>     启动真实 TCP 服务，等待上位机连接下发 JSON 命令
//   --tcploopback      启动服务后本机连一条连接做一次收发环回（需可建 socket）
//
// 报文：4 字节大端长度前缀 + UTF-8 JSON
//   请求 { "Func":"ExecCmd", "CmdID":"...", "Param": {...} }
//   响应 { "Success":true, "ErrCode":0, "JsResult":"{...Result/data/errorMsg...}" }
// ============================================================================

#include <atomic>
#include <chrono>
#include <cstdint>
#include <cstdio>
#include <cstring>
#include <string>
#include <thread>
#include <vector>

#include "NetworkModule/object/comm_object.h"
#include "NetworkModule/frame/frame_codec.h"
#include "CommonModule/json/mini_json.h"
#include "MotionCardModule/platform/sim/host_platform_build.h"
#include "NetworkModule/transport/posix/posix_tcp_server.h"

using namespace RTOSDevControlModule;

namespace {

int g_pass = 0;
bool g_failed = false;

void expect(bool cond, const char* msg) {
    if (cond) { ++g_pass; std::printf("[PASS] %s\n", msg); }
    else { g_failed = true; std::printf("[FAIL] %s\n", msg); }
}

std::string frame(const std::string& cmd, const std::string& param,
                  const std::string& func = "ExecCmd") {
    std::string payload =
        std::string("{\"Func\":\"") + func + "\",\"CmdID\":\"" + cmd +
        "\",\"Param\":" + (param.empty() ? "{}" : param) + "}";
    return comm::FrameCodec::encode(payload);
}

// 取收集到的字节里最后一帧响应
bool lastResponse(const std::vector<uint8_t>& bytes, bool& success, gf::Json& js) {
    comm::FrameCodec dec;
    std::string fr;
    bool any = dec.feed(bytes.data(), bytes.size(), fr);
    if (!any) return false;
    for (;;) {
        gf::Json env;
        if (gf::Json::parse(fr, env) && env.isObject()) {
            success = env.getBool("Success", false);
            gf::Json::parse(env.getString("JsResult", ""), js);
        }
        if (!dec.next(fr)) break;
    }
    return true;
}

std::string text(const gf::Json& js, const std::string& key) {
    const gf::Json* v = js.find(key);
    if (!v) return std::string();
    if (v->isString()) return v->asString();
    if (v->isBool()) return v->asBool() ? "true" : "false";
    if (v->isNumber()) {
        char b[40]; std::snprintf(b, sizeof(b), "%.15g", v->asNumber()); return b;
    }
    return std::string();
}

int runSelftest() {
    auto module = host::makeVirtualModule();
    expect(module != nullptr, "模块装配");

    std::vector<uint8_t> cap;
    comm::CommObject comm(module.get(),
        [&](const uint8_t* d, size_t n) { cap.insert(cap.end(), d, d + n); });

    auto run = [&](const std::string& cmd, const std::string& param) {
        cap.clear();
        std::string f = frame(cmd, param);
        comm.onReceived(reinterpret_cast<const uint8_t*>(f.data()), f.size());
        bool ok = false;
        gf::Json js;
        bool got = lastResponse(cap, ok, js);
        expect(got, ("有响应: " + cmd).c_str());
        return std::pair<bool, gf::Json>(ok && text(js, "Result") == "0", js);
    };

    expect(run("SingleAxisAbsoluteMove",
        "{\"CommandParam\":{\"LogicAxis\":\"AXIS-Z-0001\",\"Speed\":100,"
        "\"Acceleration\":500,\"TargetPosition\":88.8}}").first,
        "单轴绝对移动");
    expect(run("SingleAxisRelativeMove",
        "{\"CommandParam\":{\"LogicAxis\":\"AXIS-Z-0001\",\"Speed\":100,"
        "\"Acceleration\":500,\"Distance\":1.2}}").first,
        "单轴相对移动");
    expect(run("SingleAxisGoHome",
        "{\"CommandParam\":{\"LogicAxis\":\"AXIS-Y-0001\"}}").first, "单轴回零");
    expect(run("SingleAxisVelocityMove",
        "{\"CommandParam\":{\"LogicAxis\":\"AXIS-Z-0001\",\"Speed\":50}}").first,
        "单轴连续运动");
    expect(run("SingleAxisStop",
        "{\"CommandParam\":{\"LogicAxis\":\"AXIS-Z-0001\"}}").first, "单轴停止");
    expect(run("TwoAxisLinearInterpolation",
        "{\"AxisGuids\":[\"AXIS-Z-0001\",\"AXIS-Y-0001\"],"
        "\"TargetPosition\":[10,20],\"Speed\":100,\"Acceleration\":500}").first,
        "两轴直线插补");
    expect(run("SetIOOutput",
        "{\"IOGuid\":\"IO-OUT-0\",\"Level\":true}").first, "IO输出");
    expect(run("GetIOInput", "{\"IOGuid\":\"IO-IN-0\"}").first, "IO输入读取");
    expect(run("SearchMark",
        "{\"VisionID\":\"VISION-VIRTUAL\",\"ModelName\":\"M1\"}").first, "视觉定位");

    // 错误路径
    expect(!run("SingleAxisAbsoluteMove",
        "{\"CommandParam\":{\"LogicAxis\":\"AXIS-NOPE\",\"TargetPosition\":1}}").first,
        "未绑定逻辑轴报错");
    expect(!run("NotExistsCmd", "{}").first, "未知命令报错");
    expect(!run("ConnectRFID", "{\"DeviceAddress\":1}").first, "无RFID读头报错");

    // 装配期项目配置：硬件形态来自 DeviceControlModule/config/project_wiring.hpp 接线表，
    // 通信方式由 project_parts.hpp 的编译开关裁剪；设备控制指令只落到统一接口。
    const int  expectedCards = 1 + (project::EnableBusEthercat ? 1 : 0)
                                   + (project::EnableBusParallel ? 1 : 0);
    const char* busAxisGuid  = project::EnableBusEthercat ? "AXIS-ECAT-0"
                             : (project::EnableBusParallel ? "AXIS-FMC-0" : nullptr);
    expect(module->electrical()->cardCount() == std::size_t(expectedCards) &&
           module->electrical()->deviceCount() == 1 &&
           module->electrical()->visionCount() == 1,
           "接线表装配：卡/设备/视觉数量符合项目配置");
    if (busAxisGuid != nullptr) {
        expect(run("SingleAxisAbsoluteMove",
            std::string("{\"CommandParam\":{\"LogicAxis\":\"") + busAxisGuid +
            "\",\"Speed\":50,\"Acceleration\":300,\"TargetPosition\":12.5}}").first,
            "项目配置选定的总线卡，其轴开机即可运动");
    }
    if (project::EnableBusParallel) {
        expect(module->electrical()->tryGetCard("CARD-FMC-0001") != nullptr,
               "项目配置启用了并行总线：并口卡已装配");
    } else {
        expect(module->electrical()->tryGetCard("CARD-FMC-0001") == nullptr,
               "项目配置未启用并行总线：并口卡未被装配（编译期裁剪）");
    }

    // 运行期硬件配置指令是否注册，完全由项目配置开关决定
#if PROJECT_PART_ENABLE_RUNTIME_HW_CONFIG
    expect(module->executor()->plugins().contains("RegisterMotionCard"),
           "项目配置已打开运行期硬件配置指令");
#else
    expect(!run("RegisterMotionCard",
        "{\"CardGuid\":\"CARD-DEMO-9\",\"CardName\":\"x\","
        "\"CardType\":\"CIA402_MOTION_CARD\","
        "\"AxisCount\":1,\"AxisGuid0\":\"AXIS-DEMO-9\",\"AxisIndex0\":0}").first,
        "运行期硬件配置指令已被项目配置裁剪（未注册指令）");
#endif

    expect(module->executor()->plugins().count() ==
           std::size_t(30 + (project::EnableRuntimeHwConfig ? 3 : 0)),
           "指令插件数量符合项目配置(业务29+诊断1+可选运行期配置3)");

    std::printf("\n自检完成：%d 项通过%s。\n", g_pass, g_failed ? "，存在失败" : "，全部通过");
    return g_failed ? 1 : 0;
}

int runServe(int port) {
    auto module = host::makeVirtualModule();
    comm::PosixTcpServer server(port,
        [&module](comm::PosixTcpLink& link) -> comm::LinkHandler {
            // 每条连接一个通讯对象；发送下沉绑定到该连接
            auto commObj = std::make_shared<comm::CommObject>(
                module.get(),
                [&link](const uint8_t* d, size_t n) { link.send(d, n); });
            return [commObj](const uint8_t* d, size_t n) {
                commObj->onReceived(d, n);
            };
        });

    if (!server.start()) {
        std::printf("TCP 服务启动失败，端口 %d\n", port);
        return 2;
    }
    std::printf("TCP 服务已启动，监听端口 %d，等待上位机连接（Ctrl+C 退出）...\n", port);
    while (server.running()) std::this_thread::sleep_for(std::chrono::seconds(1));
    return 0;
}

}  // namespace

int main(int argc, char** argv) {
    if (argc >= 2 && std::strcmp(argv[1], "--serve") == 0) {
        int port = (argc >= 3) ? std::atoi(argv[2]) : 9000;
        return runServe(port);
    }
    if (argc >= 2 && std::strcmp(argv[1], "--tcploopback") == 0) {
        std::printf("提示：TCP 环回请使用 --serve 启动后用上位机/脚本连接验证。\n");
        return runServe(9000);
    }
    return runSelftest();
}
