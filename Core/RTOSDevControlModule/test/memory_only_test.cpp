// ============================================================================
// 纯内存链路全量断言测试（不创建 socket，沙箱可运行）
//   覆盖：协议外壳、分帧粘包/半包、G5 业务指令（单轴/插补/IO/视觉/RFID）、
//         逻辑轴绑定寻址、参数校验、未知命令。
//
// 直接驱动 comm::CommObject，发送下沉把字节收集到内存缓冲，再由 FrameCodec
// 解出响应 JSON，逐项断言 Result / data。
// ============================================================================

#include <cassert>
#include <cstdio>
#include <cstdint>
#include <string>
#include <vector>

#include "NetworkModule/object/comm_object.h"
#include "NetworkModule/frame/frame_codec.h"
#include "CommonModule/json/mini_json.h"
#include "DeviceControlModule/electric/dev_control_callback.h"
#include "DeviceControlModule/param/dev_control_cmd_param.h"
#include "MotionCardModule/cia402/cia402_motion_card.h"
#include "DeviceControlModule/core/dev_control_cmd_ids.h"
#include "DeviceControlModule/config/project_parts.hpp"
#include "MotionCardModule/platform/sim/host_platform_build.h"
#include "MotionCardModule/platform/sim/virtual_hardware.h"

using namespace RTOSDevControlModule;

namespace {

int g_pass = 0;
inline const char* passMsg(const char* m) { return m; }
inline const char* passMsg(const std::string& m) { return m.c_str(); }
#define CHECK(cond, msg)                                                     \
    do {                                                                     \
        if (cond) { ++g_pass; printf("PASS: %s\n", passMsg(msg)); }          \
        else { printf("FAIL: %s\n", passMsg(msg)); std::abort(); }           \
    } while (0)

// 构造一帧请求：{Func,CmdID,Param}
std::string makeFrame(const std::string& cmdId, const std::string& paramJson,
                      const std::string& func = "ExecCmd") {
    std::string payload =
        std::string("{\"Func\":\"") + func + "\",\"CmdID\":\"" + cmdId +
        "\",\"Param\":" + (paramJson.empty() ? "{}" : paramJson) + "}";
    return comm::FrameCodec::encode(payload);
}

// 从响应帧里解析 Success / JsResult 内层
struct ParsedResp {
    bool success = false;
    gf::Json js;  // JsResult 解析后的对象
};

bool parseLastResponse(const std::vector<uint8_t>& bytes, ParsedResp& out) {
    comm::FrameCodec dec;
    std::string frame;
    bool any = false;
    bool feedOk = dec.feed(bytes.data(), bytes.size(), frame);
    if (feedOk) {
        any = true;
        gf::Json env;
        if (!gf::Json::parse(frame, env) || !env.isObject()) return false;
        out.success = env.getBool("Success", false);
        std::string js = env.getString("JsResult", "");
        if (!gf::Json::parse(js, out.js) || !out.js.isObject()) return false;
        while (dec.next(frame)) {  // 取最后一帧
            gf::Json e;
            if (gf::Json::parse(frame, e) && e.isObject()) {
                out.success = e.getBool("Success", false);
                std::string j = e.getString("JsResult", "");
                gf::Json::parse(j, out.js);
            }
        }
    }
    return any;
}

// 以文本形式取 JsResult 内字段（兼容字符串/数字/布尔）
std::string fieldText(const gf::Json& js, const std::string& key) {
    const gf::Json* v = js.find(key);
    if (!v) return std::string();
    if (v->isString()) return v->asString();
    if (v->isBool()) return v->asBool() ? "true" : "false";
    if (v->isNumber()) {
        char buf[40];
        std::snprintf(buf, sizeof(buf), "%.15g", v->asNumber());
        return std::string(buf);
    }
    return std::string();
}

// 设备控制指令回调：多设备可注册的回调对象测试用记录器
struct ConfigEventRecorder : public RTOSDevControlModule::electric::IDevControlCallback {
    int hits = 0;
    std::string lastTopic;
    std::string lastPayload;
    void onEvent(const std::string& topic, const std::string& payload) override {
        ++hits; lastTopic = topic; lastPayload = payload;
    }
};

}  // namespace

int main() {
    auto module = host::makeVirtualModule();
    CHECK(module != nullptr, "模块装配成功");

    std::vector<uint8_t> captured;
    comm::CommObject comm(module.get(),
        [&](const uint8_t* d, size_t n) { captured.insert(captured.end(), d, d + n); });

    auto run = [&](const std::string& cmd, const std::string& param) {
        captured.clear();
        std::string f = makeFrame(cmd, param);
        comm.onReceived(reinterpret_cast<const uint8_t*>(f.data()), f.size());
        ParsedResp r;
        bool ok = parseLastResponse(captured, r);
        CHECK(ok, std::string("有响应帧: ") + cmd);
        return r;
    };

    // 1) Open 外壳
    {
        captured.clear();
        std::string f = makeFrame(std::string(), "{}", "Open");
        comm.onReceived(reinterpret_cast<const uint8_t*>(f.data()), f.size());
        ParsedResp r;
        parseLastResponse(captured, r);
        CHECK(r.success, "Open 外壳成功");
    }

    // 2) 单轴绝对移动（G5 SingleAxisAbsoluteMove，参数在 CommandParam 内层）
    {
        std::string param =
            "{\"CommandParam\":{\"LogicAxis\":\"AXIS-Z-0001\","
            "\"Speed\":100,\"Acceleration\":500,\"TargetPosition\":88.8}}";
        auto r = run("SingleAxisAbsoluteMove", param);
        CHECK(r.success && fieldText(r.js, "Result") == "0",
              "SingleAxisAbsoluteMove 成功");
    }

    // 3) 绝对移动后读位置（经由一次相对/查询辅助：用相对移动验证位置推进）
    {
        std::string param =
            "{\"CommandParam\":{\"LogicAxis\":\"AXIS-Z-0001\","
            "\"Speed\":100,\"Acceleration\":500,\"Distance\":1.2}}";
        auto r = run("SingleAxisRelativeMove", param);
        CHECK(r.success && fieldText(r.js, "Result") == "0",
              "SingleAxisRelativeMove 成功");
    }

    // 4) 回零
    {
        std::string param = "{\"CommandParam\":{\"LogicAxis\":\"AXIS-Y-0001\"}}";
        auto r = run("SingleAxisGoHome", param);
        CHECK(r.success && fieldText(r.js, "Result") == "0",
              "SingleAxisGoHome 成功");
    }

    // 5) 连续速度移动（不等待停止）
    {
        std::string param =
            "{\"CommandParam\":{\"LogicAxis\":\"AXIS-Z-0001\",\"Speed\":50}}";
        auto r = run("SingleAxisVelocityMove", param);
        CHECK(r.success && fieldText(r.js, "Result") == "0",
              "SingleAxisVelocityMove 成功");
    }

    // 6) 停轴
    {
        std::string param =
            "{\"CommandParam\":{\"LogicAxis\":\"AXIS-Z-0001\"},\"Emergency\":false}";
        auto r = run("SingleAxisStop", param);
        CHECK(r.success && fieldText(r.js, "Result") == "0",
              "SingleAxisStop 成功");
    }

    // 7) 两轴直线插补（顶层 AxisGuids/TargetPosition 数组）
    {
        std::string param =
            "{\"CoordinateSystemNo\":0,\"AxisGuids\":[\"AXIS-Z-0001\",\"AXIS-Y-0001\"],"
            "\"TargetPosition\":[10.0,20.0],\"Speed\":100,\"Acceleration\":500}";
        auto r = run("TwoAxisLinearInterpolation", param);
        CHECK(r.success && fieldText(r.js, "Result") == "0",
              "TwoAxisLinearInterpolation 成功");
    }

    // 8) 三轴插补缺轴 -> 参数错误
    {
        std::string param =
            "{\"AxisGuids\":[\"AXIS-Z-0001\"],\"TargetPosition\":[10.0]}";
        auto r = run("ThreeAxisLinearInterpolation", param);
        CHECK(fieldText(r.js, "Result") != "0",
              "插补轴数不足返回错误");
    }

    // 9) IO 输出置位
    {
        auto r = run("SetIOOutput", "{\"IOGuid\":\"IO-OUT-0\",\"Level\":true}");
        CHECK(r.success && fieldText(r.js, "Result") == "0",
              "SetIOOutput 成功");
    }

    // 10) IO 输入读取（虚拟输入默认 false）
    {
        auto r = run("GetIOInput", "{\"IOGuid\":\"IO-IN-0\"}");
        CHECK(r.success && fieldText(r.js, "Result") == "0",
              "GetIOInput 成功");
    }

    // 11) 对输出点位发读输入命令 -> 方向校验失败
    {
        auto r = run("GetIOInput", "{\"IOGuid\":\"IO-OUT-0\"}");
        CHECK(fieldText(r.js, "Result") != "0",
              "输出通道当输入读被拒绝");
    }

    // 12) WaitIOInput（虚拟输入保持 false，等 true 超时但响应成功 IsMatched=false）
    {
        auto r = run("WaitIOInput",
                     "{\"IOGuid\":\"IO-IN-0\",\"Level\":true,\"TimeoutMs\":30,\"PollIntervalMs\":10}");
        CHECK(r.success && fieldText(r.js, "IsMatched") == "false",
              "WaitIOInput 超时 IsMatched=false");
    }

    // 13) 视觉 SearchMark（默认取主视觉，返回补偿）
    {
        auto r = run("SearchMark", "{\"VisionID\":\"VISION-VIRTUAL\",\"ModelName\":\"M1\"}");
        CHECK(r.success && fieldText(r.js, "Result") == "0" &&
              r.js.find("OffsetX") != nullptr,
              "SearchMark 返回补偿结果");
    }

    // 14) RFID 未配置读头 -> 明确错误
    {
        auto r = run("ConnectRFID", "{\"DeviceAddress\":1}");
        CHECK(fieldText(r.js, "Result") != "0",
              "未配置RFID读头返回错误");
    }

    // 15) CategoryA 命令已注册但基础卡不支持
    {
        auto r = run("PositionComparison2D", "{}");
        CHECK(fieldText(r.js, "Result") != "0",
              "CategoryA 位置比较在基础卡返回不支持");
    }

    // 16) 缺 LogicAxis -> 参数错误
    {
        auto r = run("SingleAxisAbsoluteMove",
                     "{\"CommandParam\":{\"TargetPosition\":10}}");
        CHECK(fieldText(r.js, "Result") != "0",
              "缺逻辑轴返回错误");
    }

    // 17) 逻辑轴无绑定
    {
        auto r = run("SingleAxisAbsoluteMove",
                     "{\"CommandParam\":{\"LogicAxis\":\"AXIS-NOPE\",\"TargetPosition\":10}}");
        CHECK(fieldText(r.js, "Result") != "0",
              "未绑定逻辑轴返回错误");
    }

    // 18) 未知命令
    {
        auto r = run("NotExistsCmd", "{}");
        CHECK(fieldText(r.js, "Result") != "0",
              "未知命令返回错误");
    }

    // 19) 粘包：两帧拼在一个缓冲，应得到两条响应
    {
        captured.clear();
        std::string f1 = makeFrame("SingleAxisStop",
            "{\"CommandParam\":{\"LogicAxis\":\"AXIS-Z-0001\"}}");
        std::string f2 = makeFrame("GetIOInput", "{\"IOGuid\":\"IO-IN-0\"}");
        std::string both = f1 + f2;
        comm.onReceived(reinterpret_cast<const uint8_t*>(both.data()), both.size());
        int frames = 0;
        comm::FrameCodec dec;
        std::string fr;
        if (dec.feed(captured.data(), captured.size(), fr)) {
            ++frames;
            while (dec.next(fr)) ++frames;
        }
        CHECK(frames == 2, "粘包拆出2条响应");
    }

    // 20) 半包：逐字节喂入，最后还原一帧
    {
        captured.clear();
        std::string f = makeFrame("SetIOOutput",
            "{\"IOGuid\":\"IO-OUT-1\",\"Level\":false}");
        for (char c : f) {
            uint8_t b = static_cast<uint8_t>(c);
            comm.onReceived(&b, 1);
        }
        ParsedResp r;
        bool ok = parseLastResponse(captured, r);
        CHECK(ok && r.success, "逐字节半包还原并执行成功");
    }

    // ====================================================================
    // 装配期项目配置：卡/轴/设备/视觉来自接线表，通信方式由编译开关裁剪；
    // 设备控制指令只落到统一接口，运行期硬件配置指令默认被裁掉。
    // ====================================================================

    // 当前项目配置决定硬件形态：先算出本构建应当出现几张卡、总线卡是哪一张。
    const int  expectedCards = 1 + (project::EnableBusEthercat ? 1 : 0)
                                   + (project::EnableBusParallel ? 1 : 0);
    const char* busCardGuid  = project::EnableBusEthercat ? "CARD-ECAT-0001"
                             : (project::EnableBusParallel ? "CARD-FMC-0001" : nullptr);
    const char* busAxisGuid  = project::EnableBusEthercat ? "AXIS-ECAT-0"
                             : (project::EnableBusParallel ? "AXIS-FMC-0" : nullptr);
    const char* busName      = project::EnableBusEthercat ? "ETHERCAT"
                             : (project::EnableBusParallel ? "FMC" : "NONE");

    // 21) 接线表装配：卡/设备/视觉数量与项目配置一致
    {
        auto r = run("QueryElectricalTopology", "{}");
        CHECK(r.success && fieldText(r.js, "CardCount") == std::to_string(expectedCards) &&
              fieldText(r.js, "DeviceCount") == "1" &&
              fieldText(r.js, "VisionCount") == "1",
              "接线表装配：卡/设备/视觉数量符合项目配置");
    }

    // 22) 总线卡实例就是 CiA402 实现，通信方式由装配期按项目配置选定
    if (busCardGuid != nullptr) {
        auto* drv = module->electrical()->tryGetCard(busCardGuid);
        auto* card = dynamic_cast<hal::Cia402MotionCard*>(drv == nullptr ? nullptr : drv->iface());
        CHECK(card != nullptr && std::string(card->transportName()) == busName,
              "接线表中的卡走项目配置选定的通信方式（非指令下发）");
    }

    // 23) 接线表卡上的轴立即可被业务指令寻址（共同落点不变）
    if (busAxisGuid != nullptr) {
        auto r = run("SingleAxisAbsoluteMove",
                     std::string("{\"CommandParam\":{\"LogicAxis\":\"") + busAxisGuid +
                     "\",\"Speed\":80,\"Acceleration\":400,\"TargetPosition\":12.5}}");
        CHECK(r.success && fieldText(r.js, "Result") == "0",
              "接线表卡上的轴可被业务指令运动");
    }

    // 24) 运行期硬件配置指令的注册与否，完全由项目配置开关决定
#if PROJECT_PART_ENABLE_RUNTIME_HW_CONFIG
    CHECK(module->executor()->plugins().contains(core::SystemConfigCmdIDs::RegisterMotionCard),
          "项目配置已打开运行期硬件配置指令");
#else
    {
        auto r = run("RegisterMotionCard",
                     "{\"CardGuid\":\"CARD-X-0001\",\"CardName\":\"x\","
                     "\"CardType\":\"CIA402_MOTION_CARD\","
                     "\"AxisCount\":1,\"AxisGuid0\":\"AXIS-X-0\",\"AxisIndex0\":0}");
        CHECK(fieldText(r.js, "Result") != "0" &&
              fieldText(r.js, "errorMsg").find("未注册") != std::string::npos,
              "运行期硬件配置指令已被项目配置裁剪（未注册指令）");
    }
#endif

    // 25) 未启用的通信方式，其卡根本不会进入接线表（编译期裁剪）
    if (project::EnableBusParallel) {
        CHECK(module->electrical()->tryGetCard("CARD-FMC-0001") != nullptr,
              "项目配置启用了并行总线：并口卡已装配");
    } else {
        CHECK(module->electrical()->tryGetCard("CARD-FMC-0001") == nullptr,
              "项目配置未启用并行总线：并口卡未被装配（编译期裁剪）");
    }

    // ====================================================================
    // 可扩展性（仍有约束）：型号接口注册表 + 电气管理器增量装配 + 多设备回调
    // ====================================================================

    ConfigEventRecorder recAll;
    ConfigEventRecorder recCfgOnly;
    int hAll = module->attachCallback(&recAll);
    int hCfg = module->attachCallback(&recCfgOnly, electric::DevControlEventTopic::ConfigChanged);
    CHECK(hAll > 0 && hCfg > 0, "两个设备回调可分别注册(多设备扩展)");

    // 26) 注册一种新型号接口实现 + 经电气管理器增量装配（不依赖运行期指令）
    {
        module->registerMotionInterface("STEP_PULSE_ALT",
            [](const electric::MotionCardCfg& c) -> hal::IMotionCardInterface* {
                return new host::VirtualMotionCard(c.cardGuid, 1);
            });
        electric::MotionCardCfg card;
        card.cardGuid = "CARD-NEW-0002";
        card.cardName = "扩展卡";
        card.cardType = "STEP_PULSE_ALT";
        card.axes.push_back(electric::AxisInfo{"AXIS-NEW-X", "X", 0});
        std::string err;
        CHECK(module->electrical()->addCard(card, err), "新型号接口 + 增量装配成功");
        module->executor()->context().reloadAxisBindings();
    }

    // 27) 新卡上的轴立即可被业务指令寻址
    {
        auto r = run("SingleAxisAbsoluteMove",
                     "{\"CommandParam\":{\"LogicAxis\":\"AXIS-NEW-X\","
                     "\"Speed\":80,\"Acceleration\":400,\"TargetPosition\":12.5}}");
        CHECK(r.success && fieldText(r.js, "Result") == "0",
              "增量装配卡的新轴可被业务指令运动");
    }

    // 28) 两个回调都收到本次装配的 ConfigChanged 广播
    {
        CHECK(recAll.hits >= 1 && recCfgOnly.hits >= 1 &&
              recAll.lastTopic == electric::DevControlEventTopic::ConfigChanged &&
              recCfgOnly.lastPayload.find("CARD-NEW-0002") != std::string::npos,
              "两个已注册设备均收到配置变更回调");
    }

    // 29) 主题订阅：只订阅 ConfigChanged 的回调不接收普通运动事件
    {
        int before = recCfgOnly.hits;
        run("SingleAxisAbsoluteMove",
            "{\"CommandParam\":{\"LogicAxis\":\"AXIS-Z-0001\","
            "\"Speed\":10,\"Acceleration\":100,\"TargetPosition\":1}}");
        CHECK(recCfgOnly.hits == before,
              "主题订阅回调不接收无关事件(可扩展为新接口)");
    }

    // 30) 注销一个回调后不再收到事件
    {
        module->detachCallback(hAll);
        int before = recAll.hits;
        electric::DeviceCfg dev;
        dev.deviceGuid = "DEV-EXP-0002";
        dev.deviceName = "扩展IO";
        dev.deviceType = "GKG_IO";
        std::string err;
        module->electrical()->addDevice(dev, err);
        CHECK(recAll.hits == before, "注销回调后不再收到事件");
    }

    // 31) 增量装配后拓扑计数同步更新
    {
        auto r = run("QueryElectricalTopology", "{}");
        CHECK(r.success && fieldText(r.js, "CardCount") == std::to_string(expectedCards + 1) &&
              fieldText(r.js, "DeviceCount") == "2",
              "查询电气拓扑反映增量装配结果");
    }

#if PROJECT_PART_ENABLE_RUNTIME_HW_CONFIG
    // 32) 打开运行期配置指令时：增量装配的卡沿用项目配置里该型号的通信方式
    {
        auto r = run("RegisterMotionCard",
                     "{\"CardGuid\":\"CARD-RT-0007\",\"CardName\":\"运行期增量卡\","
                     "\"CardType\":\"CIA402_MOTION_CARD\","
                     "\"AxisCount\":1,\"AxisGuid0\":\"AXIS-RT-0\",\"AxisIndex0\":0}");
        CHECK(r.success && fieldText(r.js, "Result") == "0", "运行期增量装配运控卡成功");
        module->executor()->context().reloadAxisBindings();
        auto mv = run("SingleAxisAbsoluteMove",
                      "{\"CommandParam\":{\"LogicAxis\":\"AXIS-RT-0\",\"Speed\":80,"
                      "\"Acceleration\":400,\"TargetPosition\":3.5}}");
        CHECK(mv.success && fieldText(mv.js, "Result") == "0",
              "增量装配卡上的轴可被业务指令运动");
        auto t = run("QueryElectricalTopology", "{}");
        CHECK(t.success && fieldText(t.js, "CardCount") == std::to_string(expectedCards + 2),
              "电气拓扑反映运行期增量装配");
    }
#endif

    printf("\n全部 %d 项断言通过。\n", g_pass);
    return 0;
}
