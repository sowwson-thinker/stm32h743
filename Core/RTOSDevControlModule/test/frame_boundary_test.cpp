// 分帧器（FrameCodec）边界与健壮性白盒测试
// ============================================================================
// 直接对 comm::FrameCodec 施加字节级输入，验证：
//   1. 编码/解码往返、粘包、半包、缺字节不产出
//   2. 非法长度前缀（0）的重同步
//   3. 伪长度前缀 / 截断帧不再吞掉后续真帧（加固版已修复，逐条回归）
//
// 第 3 组说明（加固版帧格式 = 4 字节魔数 + 4 字节大端长度 + 负载）：
//   旧版只有裸长度前缀，任何落在 [1, kMaxPayload] 的误判长度都会被当成真帧长，
//   解析器随即进入"等待 n 字节负载"状态，把后续真帧的字节吞进假帧，
//   表现为该连接此后**静默无响应**（不是报错，而是命令石沉大海）。
//   加固版在最前面加了 4 字节固定魔数：错位后必须连续 4 字节命中魔数才可能被
//   误认成帧头，否则立刻丢 1 字节前移重同步，几个字节内即可重新对齐。
//   本组用例正是回归这一行为。
//
// 断言方向由宏控制（默认加固，可直接编译运行）：
//   定义   RTOSDEV_FRAME_HARDENED —— 断言"加固后不再吞帧"（默认值）
//   定义   RTOSDEV_FRAME_LEGACY   —— 断言"缺陷成立"，仅用于对照旧版源码
// ============================================================================

#ifndef RTOSDEV_FRAME_HARDENED
#define RTOSDEV_FRAME_HARDENED 1
#endif

#include "NetworkModule/frame/frame_codec.h"

#include <cstdint>
#include <cstdio>
#include <string>

using RTOSDevControlModule::comm::FrameCodec;

static int g_pass = 0;
static int g_fail = 0;

static void check(bool cond, const std::string& name) {
    if (cond) {
        ++g_pass;
        std::printf("  [PASS] %s\n", name.c_str());
    } else {
        ++g_fail;
        std::printf("  [FAIL] %s\n", name.c_str());
    }
}

static const char* kProbe =
    "{\"Func\":\"ExecCmd\",\"CmdID\":\"QueryElectricalTopology\",\"Param\":{}}";

static std::string bigEndian(uint32_t n) {
    std::string h(4, '\0');
    h[0] = static_cast<char>((n >> 24) & 0xFF);
    h[1] = static_cast<char>((n >> 16) & 0xFF);
    h[2] = static_cast<char>((n >> 8) & 0xFF);
    h[3] = static_cast<char>(n & 0xFF);
    return h;
}

static bool isProbe(const std::string& s) {
    // 必须是完整探针负载：若只做子串匹配，长度恰好的"假帧"会包含该子串造成误判。
    return s == kProbe;
}

// 先喂入 4 字节伪长度前缀，再喂入一条真实帧；判断真帧还能不能被取出。
static bool survivesBadPrefix(uint32_t prefix) {
    FrameCodec codec;
    std::string frame;
    std::string p = bigEndian(prefix);
    codec.feed(reinterpret_cast<const uint8_t*>(p.data()), p.size(), frame);

    std::string good = FrameCodec::encode(kProbe);
    if (codec.feed(reinterpret_cast<const uint8_t*>(good.data()), good.size(), frame)
        && isProbe(frame)) {
        return true;
    }
    while (codec.next(frame)) {
        if (isProbe(frame)) return true;
    }
    return false;
}

// 声明 declared 字节、实际只发 sent 字节；再喂一条真实帧看能否取出。
static bool survivesTruncated(uint32_t declared, std::size_t sent) {
    FrameCodec codec;
    std::string frame;
    std::string fake = bigEndian(declared) + std::string(sent, '{');
    codec.feed(reinterpret_cast<const uint8_t*>(fake.data()), fake.size(), frame);

    std::string good = FrameCodec::encode(kProbe);
    if (codec.feed(reinterpret_cast<const uint8_t*>(good.data()), good.size(), frame)
        && isProbe(frame)) {
        return true;
    }
    while (codec.next(frame)) {
        if (isProbe(frame)) return true;
    }
    return false;
}

// ---- 1. 常规分帧 -----------------------------------------------------------
static void testRoundTrip() {
    FrameCodec codec;
    std::string frame;
    std::string f = FrameCodec::encode("hello");
    bool got = codec.feed(reinterpret_cast<const uint8_t*>(f.data()), f.size(), frame);
    check(got && frame == "hello", "单帧编码/解码往返");
}

static void testCoalesced() {
    FrameCodec codec;
    std::string frame;
    std::string all = FrameCodec::encode("A") + FrameCodec::encode("BB") + FrameCodec::encode("CCC");
    int n = 0;
    if (codec.feed(reinterpret_cast<const uint8_t*>(all.data()), all.size(), frame)) ++n;
    while (codec.next(frame)) ++n;
    check(n == 3, "粘包：一次喂入 3 帧取出 3 帧");
}

static void testByteByByte() {
    FrameCodec codec;
    std::string frame;
    std::string f = FrameCodec::encode(kProbe);
    bool got = false;
    for (std::size_t i = 0; i < f.size(); ++i) {
        if (codec.feed(reinterpret_cast<const uint8_t*>(&f[i]), 1, frame) && isProbe(frame)) {
            got = true;
            break;
        }
    }
    check(got, "半包：逐字节喂入仍能还原一帧");
}

static void testPartialNoFrame() {
    FrameCodec codec;
    std::string frame;
    std::string f = FrameCodec::encode(kProbe);
    bool produced = codec.feed(reinterpret_cast<const uint8_t*>(f.data()), f.size() - 1, frame);
    check(!produced, "缺 1 字节不产出帧");
}

// ---- 2. 非法前缀重同步 -----------------------------------------------------
static void testZeroPrefixResync() {
    check(survivesBadPrefix(0), "长度前缀 0：丢一字节重同步后仍能取出真帧");
}

// ---- 3. 伪长度前缀缺陷 -----------------------------------------------------
static void testBadPrefix() {
    const uint32_t cases[] = {1u, 2u, 3u, 4096u, 65535u, 65536u, 65537u};
#ifdef RTOSDEV_FRAME_HARDENED
    for (uint32_t v : cases) {
        check(survivesBadPrefix(v),
              "加固后：伪长度前缀 " + std::to_string(v) + " 不影响后续真帧");
    }
#else
    for (uint32_t v : cases) {
        check(!survivesBadPrefix(v),
              "缺陷复现：伪长度前缀 " + std::to_string(v) + " 吞掉后续真帧");
    }
#endif
}

static void testTruncatedFrame() {
#ifdef RTOSDEV_FRAME_HARDENED
    check(survivesTruncated(200u, 18u), "加固后：声明 200 只发 18 的截断帧不吞后续真帧");
    check(survivesTruncated(64u, 0u), "加固后：只发长度前缀不吞后续真帧");
#else
    check(!survivesTruncated(200u, 18u), "缺陷复现：声明 200 只发 18 的截断帧吞掉后续真帧");
    check(!survivesTruncated(64u, 0u), "缺陷复现：只发长度前缀不发负载吞掉后续真帧");
#endif
}

// ---- 4. 加固帧头：错位与旧格式残留的恢复 -----------------------------------
// 一段"裸 4 字节伪长度 + 少量数据"（代表错位残留或老上位机报文）之后紧跟
// 一条真帧，判断连接是否被毒化。
static bool survivesGarbageThenFrame(const std::string& garbage) {
    FrameCodec codec;
    std::string frame;
    codec.feed(reinterpret_cast<const uint8_t*>(garbage.data()), garbage.size(), frame);

    std::string good = FrameCodec::encode(kProbe);
    if (codec.feed(reinterpret_cast<const uint8_t*>(good.data()), good.size(), frame)
        && isProbe(frame)) {
        return true;
    }
    while (codec.next(frame)) {
        if (isProbe(frame)) return true;
    }
    return false;
}

static void testMagicResync() {
    // 伪长度 200（落在旧版合法区间）+ 仅 4 字节，无魔数 -> 应被跳过而非吞帧
    const std::string wrongMagic = std::string("\x00\x00\x00\xC8", 4);
    // 旧格式完整报文（裸长度前缀 + 负载，无魔数，且长度与负载不符）-> 应被跳过
    const std::string legacyGarbage =
        std::string("\x00\x00\x04\x00", 4) + std::string(20u, 'x');
#ifdef RTOSDEV_FRAME_HARDENED
    check(survivesGarbageThenFrame(wrongMagic), "加固后：裸伪长度头不吞后续真帧");
    check(survivesGarbageThenFrame(legacyGarbage), "加固后：旧格式残留字节不毒化连接");
#else
    check(!survivesGarbageThenFrame(wrongMagic), "缺陷复现：裸伪长度头吞掉后续真帧");
    check(!survivesGarbageThenFrame(legacyGarbage), "缺陷复现：旧格式残留字节毒化连接");
#endif
}

int main() {
    std::printf("=== 分帧器(FrameCodec) 边界与健壮性测试 ===\n");
    std::printf("[1] 常规分帧\n");
    testRoundTrip();
    testCoalesced();
    testByteByByte();
    testPartialNoFrame();

    std::printf("[2] 非法长度前缀重同步\n");
    testZeroPrefixResync();

    std::printf("[3] 伪长度前缀 / 截断帧不再吞数据（加固回归）\n");
    testBadPrefix();
    testTruncatedFrame();

    std::printf("[4] 加固帧头：错位与旧格式残留的恢复\n");
    testMagicResync();

    std::printf("\n通过 %d / 失败 %d\n", g_pass, g_fail);
    return g_fail ? 1 : 0;
}
