// ============================================================================
// host_demo_annotated.cpp —— 逐行注释版（对照 examples/host_demo.cpp 阅读）
//
// 代码与 examples/host_demo.cpp 完全一致，区别只是把每一处 C++ 语法点都
// 写成了注释。注释不参与编译，程序行为与原文件相同，可正常编译运行。
//
// 【阅读指南】原文件 169 行，语法点归为九组，可按下面顺序对照：
//   ① 头文件与 using 指令 .................... 原 13–28 行
//   ② 匿名命名空间与文件私有状态 ............. 原 30–38 行
//   ③ 默认实参与字符串运算符重载 ............. 原 40–46 行
//   ④ 引用出参与指针算术 ..................... 原 49–63 行
//   ⑤ 指针、箭头运算符与 C 风格格式化 ........ 原 65–74 行
//   ⑥ auto、智能指针与 lambda ................ 原 76–133 行
//   ⑦ 嵌套 lambda 与两种捕获方式 ............. 原 135–155 行
//   ⑧ 命令行参数 argc/argv ................... 原 159–169 行
//   ⑨ 本文件对应 FreeRTOS 的等价点 ........... 见文件末尾汇总注释
//
// 【文件作用】它是"主机端演示 / 自检程序"，不含任何框架逻辑，只做四件事：
//   装配模块 → 造一帧请求 → 把字节喂给通讯对象 → 断言响应。
//   运行方式（原文件头注释）：
//     --selftest [默认]  纯内存链路自检，不建 socket，沙箱内可跑
//     --serve <port>     起真实 TCP 服务，等上位机连进来下发 JSON 命令
//     --tcploopback      起服务后提示用上位机/脚本连一条连接做环回
//   报文格式：4 字节大端长度前缀 + UTF-8 JSON
//     请求 { "Func":"ExecCmd", "CmdID":"...", "Param": {...} }
//     响应 { "Success":true, "ErrCode":0, "JsResult":"{...Result/data/errorMsg...}" }
// ============================================================================

// ---------------------------------------------------------------------------
// 【语法点 ①】头文件包含：尖括号 < > 与双引号 " " 的区别
//   < >  → 只在系统/编译器自带的库搜索路径里找，用于标准库头。
//   " "  → 先在本项目 include 根目录里找，用于自己工程的头文件。
//   本工程把工程根 RTOSDevControlModule/ 配成了 include 根，所以 "NetworkModule/..." 这类
//   模块化路径能对上物理目录。
// ---------------------------------------------------------------------------
#include <atomic>    // 提供 std::atomic；本文件未直接使用，由服务端实现依赖带入
#include <chrono>    // 提供 std::chrono::seconds 等"时长"类型，用于休眠
#include <cstdint>   // 提供 uint8_t / int64_t 这类"定宽整数"，跨平台宽度一致
#include <cstdio>    // 提供 std::printf / std::snprintf 这两个 C 风格输出函数
#include <cstring>   // 提供 std::strcmp 等 C 风格字符串函数
#include <string>    // 提供 std::string（自动管理内存的字符串类）
#include <thread>    // 提供 std::this_thread，用来让当前线程休眠
#include <vector>    // 提供 std::vector，动态数组模板

#include "NetworkModule/object/comm_object.h"                     // 通讯对象：字节流→分帧→协议→派发
#include "NetworkModule/frame/frame_codec.h"                     // 分帧编解码器：长度前缀+JSON
#include "CommonModule/json/mini_json.h"                         // 自带 JSON：解析与取值
#include "MotionCardModule/platform/sim/host_platform_build.h"       // 主机端"虚拟模块"装配函数
#include "NetworkModule/transport/posix/posix_tcp_server.h"          // POSIX TCP 服务（真机换 port/stm32）

// 【语法点 ①续】using 指令：把命名空间 RTOSDevControlModule 里的名字"引入当前作用域"，
//   之后写 comm::CommObject 就等于写 RTOSDevControlModule::comm::CommObject。
//   注意它只是免前缀开关，并不会定义或创建任何命名空间。
using namespace RTOSDevControlModule;

// ---------------------------------------------------------------------------
// 【语法点 ②】匿名命名空间：没有名字的 namespace。
//   作用与 C 语言的 static 相同——里面的函数/变量只在本文件可见，
//   链接时不会与其他 .cpp 里的同名符号冲突。这是 C++ 推荐的"文件私有"写法。
// ---------------------------------------------------------------------------
namespace {

// 全局变量定义：`类型 名字 = 初值;`。因为位于匿名命名空间内，外部文件看不到。
int g_pass = 0;        // 统计通过的断言条数
bool g_failed = false; // 一旦有一项失败就置真，最后决定进程退出码

// 函数定义：参数 (bool cond, const char* msg)
//   const char* 是"指向只读字符的指针"，即只读的 C 风格字符串；const 表示函数内不改它。
void expect(bool cond, const char* msg) {
    // if/else 两个分支：每条断言输出一行结果，成功就累加计数，失败就置失败标志。
    if (cond) { ++g_pass; std::printf("[PASS] %s\n", msg); }      // ++g_pass 是前置自增
    else { g_failed = true; std::printf("[FAIL] %s\n", msg); }    // "\n" 是换行转义序列
}

// -------------------------------------------------------------------------
// 【语法点 ③】函数签名里的三件语法事：
//   const std::string& cmd        → 常量引用参数：不拷贝字符串，且函数内禁止改动它。
//   const std::string& func = "ExecCmd" → 默认实参：调用时不传就用这个值；
//                                        默认实参必须写在参数表最末尾。
// -------------------------------------------------------------------------
std::string frame(const std::string& cmd, const std::string& param,
                  const std::string& func = "ExecCmd") {
    // 下面这个长表达式靠 std::string 对 + 的"运算符重载"把多段文本拼起来。
    //   * "..." 里的 \" 是转义，表示一个真正的双引号字符（JSON 语法要求）。
    //   * (param.empty() ? "{}" : param) 是三目条件运算符：条件 ? 真值 : 假值；
    //     empty() 判断字符串是否为空，参数为空就补一对空花括号，保证 JSON 合法。
    std::string payload =
        std::string("{\"Func\":\"") + func + "\",\"CmdID\":\"" + cmd +
        "\",\"Param\":" + (param.empty() ? "{}" : param) + "}";
    // `::` 是作用域运算符，逐级定位到命名空间 comm 下 FrameCodec 类的静态成员函数 encode。
    // 加长度前缀后返回一整帧原始字节（以 std::string 承载）。
    return comm::FrameCodec::encode(payload);
}

// 取收集到的字节里最后一帧响应
// -------------------------------------------------------------------------
// 【语法点 ④】引用出参：bool& success 是"非常量引用"，函数改它就直接改到调用方的变量，
//   这是 C++ 里替代"输出指针"的常用写法；gf::Json& js 同理。
//   const std::vector<uint8_t>& bytes 仍是常量引用，避免拷贝整块字节。
// -------------------------------------------------------------------------
bool lastResponse(const std::vector<uint8_t>& bytes, bool& success, gf::Json& js) {
    comm::FrameCodec dec;       // 栈上对象：函数返回时自动析构，无需手动释放
    std::string fr;             // 用来接收解出的一帧
    // data() 取首元素指针，size() 取元素个数，合起来就是 C 风格接口的"指针+长度"。
    bool any = dec.feed(bytes.data(), bytes.size(), fr);
    if (!any) return false;     // 一帧都没凑齐，直接返回
    for (;;) {                  // 无限循环：for 的三个分句都留空即恒真
        gf::Json env;
        // && 是逻辑与；parse 成功且根节点是对象时，才从外壳里取字段。
        if (gf::Json::parse(fr, env) && env.isObject()) {
            success = env.getBool("Success", false);            // 取布尔字段，带默认值
            gf::Json::parse(env.getString("JsResult", ""), js);  // 取字符串字段再解析成内层对象
        }
        // next() 表示"不追加新数据，只从已累积缓冲里再取一帧"；取不到就结束循环。
        if (!dec.next(fr)) break;
    }
    return true;
}

// -------------------------------------------------------------------------
// 【语法点 ⑤】指针、箭头运算符与 C 风格格式化
//   const gf::Json* v  → 指针变量，指向"只读的 Json 对象"；查找失败时它是空指针。
//   if (!v)            → 指针可直接当布尔用，空指针即为假。
//   v->isString()      → `->` 箭头运算符，等价于"先解引用再访问成员"。
//   一串 if (...) return ...; 叫做"提前返回"，命中一条函数就结束。
// -------------------------------------------------------------------------
std::string text(const gf::Json& js, const std::string& key) {
    const gf::Json* v = js.find(key);        // find 返回指针：没找到就是 nullptr
    if (!v) return std::string();            // 返回空串（显式构造 std::string 对象）
    if (v->isString()) return v->asString(); // 字符串直接返回
    if (v->isBool()) return v->asBool() ? "true" : "false";
    if (v->isNumber()) {
        // char b[40] 是栈上定长数组；sizeof(b) 在编译期求得字节数 40，防止越界写。
        // "%.15g" 表示以 15 位有效数字输出双精度数（可能带指数形式）。
        char b[40]; std::snprintf(b, sizeof(b), "%.15g", v->asNumber()); return b;
        // 返回 b 时先隐式转成 const char*，再隐式构造出 std::string 返回，安全。
    }
    return std::string();
}

int runSelftest() {
    // 【语法点 ⑥】auto 由初值推导类型，这里推导为 std::unique_ptr<app::DevControlModuleMng>。
    // makeVirtualModule 是内联工厂：装配虚拟硬件平台 + 模块电气配置并完成 init。
    auto module = host::makeVirtualModule();
    expect(module != nullptr, "模块装配");   // 智能指针可当布尔判断是否为空

    std::vector<uint8_t> cap;   // 捕捉容器：用来收集"发出去的响应字节"
    // CommObject 构造第二参数是"发送下沉"回调。这里传的是 lambda 表达式：
    //   [&] 是引用捕获，让闭包内能直接修改外层的 cap（若按值捕获则改的是副本，无效）。
    //   cap.insert(cap.end(), d, d + n)：end() 是尾后迭代器；d + n 是指针加法，
    //   [d, d+n) 为左闭右开区间，表示把这一整段字节追加进容器。
    comm::CommObject comm(module.get(),
        [&](const uint8_t* d, size_t n) { cap.insert(cap.end(), d, d + n); });

    // 把 lambda 赋给 auto 变量，即可像普通函数一样调用；返回类型由内部 return 自动推导。
    auto run = [&](const std::string& cmd, const std::string& param) {
        cap.clear();                                       // 每次跑之前清空上次响应
        std::string f = frame(cmd, param);                 // 造出"长度前缀+JSON"的整帧
        // reinterpret_cast 在指针类型之间做"重新解释"转换：
        // 把 char 指针当成字节指针交给接口，不做内容转换。
        comm.onReceived(reinterpret_cast<const uint8_t*>(f.data()), f.size());
        bool ok = false;
        gf::Json js;
        bool got = lastResponse(cap, ok, js);              // ok / js 由这个函数写回
        // 注意生命周期：("有响应: " + cmd) 产生一个临时 std::string，
        // 它活到整条语句结束，所以紧接着取 .c_str() 在本次调用中始终有效。
        expect(got, ("有响应: " + cmd).c_str());
        // std::pair 是把两个值打包成一个对象；.first 取第一个，.second 取第二个。
        // && 逻辑与、== 字符串比较：只有"回包成功"且"内层 Result 为 0"才算这条指令通过。
        return std::pair<bool, gf::Json>(ok && text(js, "Result") == "0", js);
    };

    // 下面 9 条覆盖正常路径：单轴 5 条 + 两轴插补 + IO 输出/输入 + 视觉定位。
    // 参数键名与 G5 业务指令一致（单轴参数包在 CommandParam 里，数组用于插补）。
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
    // 插补指令用数组键 AxisGuids[] / TargetPosition[]，长度必须一致（此处 2 轴）。
    expect(run("TwoAxisLinearInterpolation",
        "{\"AxisGuids\":[\"AXIS-Z-0001\",\"AXIS-Y-0001\"],"
        "\"TargetPosition\":[10,20],\"Speed\":100,\"Acceleration\":500}").first,
        "两轴直线插补");
    expect(run("SetIOOutput",
        "{\"IOGuid\":\"IO-OUT-0\",\"Level\":true}").first, "IO输出");
    expect(run("GetIOInput", "{\"IOGuid\":\"IO-IN-0\"}").first, "IO输入读取");
    expect(run("SearchMark",
        "{\"VisionID\":\"VISION-VIRTUAL\",\"ModelName\":\"M1\"}").first, "视觉定位");

    // 错误路径：led 前的 ! 是逻辑非，把"期望失败"的用例也变成"通过"。
    expect(!run("SingleAxisAbsoluteMove",
        "{\"CommandParam\":{\"LogicAxis\":\"AXIS-NOPE\",\"TargetPosition\":1}}").first,
        "未绑定逻辑轴报错");
    expect(!run("NotExistsCmd", "{}").first, "未知命令报错");
    expect(!run("ConnectRFID", "{\"DeviceAddress\":1}").first, "无RFID读头报错");

    // 装配期项目配置：硬件形态来自 DeviceControlModule/config/project_wiring.hpp 接线表，
    // 通信方式由 project_parts.hpp 的编译开关裁剪；设备控制指令只落到统一接口。
    const int  expectedCards = 1 + (project::EnableBusEthercat ? 1 : 0)
                                   + (project::EnableBusParallel ? 1 : 0);
    expect(module->electrical()->cardCount() == std::size_t(expectedCards),
           "接线表装配：卡数与项目配置一致");
    if (project::EnableBusParallel) {
        expect(module->electrical()->tryGetCard("CARD-FMC-0001") != nullptr,
               "项目配置启用了并行总线：并口卡已装配");
    } else {
        expect(module->electrical()->tryGetCard("CARD-FMC-0001") == nullptr,
               "项目配置未启用并行总线：并口卡未被装配（编译期裁剪）");
    }

    // 默认形态插件数量 = 30（Basic 25 + CategoryA 4 + 拓扑查询 1），
    // 打开运行期配置指令时多注册 3 条 Register* 指令。
    expect(module->executor()->plugins().count() ==
           std::size_t(30 + (project::EnableRuntimeHwConfig ? 3 : 0)),
           "指令插件数量符合项目配置(业务29+诊断1+可选运行期配置3)");

    // 三个实参：%d 对应 int，%s 对应 C 字符串；参数不足或类型不符会有告警，故上面统一用 .c_str()
    std::printf("\n自检完成：%d 项通过%s。\n", g_pass, g_failed ? "，存在失败" : "，全部通过");
    // bool 会隐式转成 int：成功返回 0，失败返回 1，直接作为进程退出码。
    return g_failed ? 1 : 0;
}

int runServe(int port) {
    auto module = host::makeVirtualModule();
    // ---------------------------------------------------------------------
    // 【语法点 ⑦】嵌套 lambda 与两种捕获方式
    //   外层 lambda 捕获 [&module]：按引用捕获上面的智能指针（服务线程运行期间 module 一直存活）。
    //   `-> comm::LinkHandler` 是"尾置返回类型"写法：返回类型写在参数表之后。
    // ---------------------------------------------------------------------
    comm::PosixTcpServer server(port,
        [&module](comm::PosixTcpLink& link) -> comm::LinkHandler {
            // 每条连接一个通讯对象；发送下沉绑定到该连接
            // make_shared 创建"共享所有权"智能指针，可被下面的内层 lambda 复制持有，
            // 保证该连接存活期间通讯对象不被销毁。
            // 内层 [&link] 按引用捕获连接对象；link 是回调参数，在本次回调内有效，
            // 且被复制进闭包用于后续发送——服务端保证该连接存活到断开为止。
            auto commObj = std::make_shared<comm::CommObject>(
                module.get(),
                [&link](const uint8_t* d, size_t n) { link.send(d, n); });
            // 返回"接收处理函数"：这里改成按值捕获 [commObj]，把共享指针复制进闭包，
            // 于是即便外层回调已结束，连接上的数据仍能安全交给通讯对象处理。
            return [commObj](const uint8_t* d, size_t n) {
                commObj->onReceived(d, n);
            };
        });

    if (!server.start()) {
        std::printf("TCP 服务启动失败，端口 %d\n", port);
        return 2;
    }
    std::printf("TCP 服务已启动，监听端口 %d，等待上位机连接（Ctrl+C 退出）...\n", port);
    // 条件循环 + 线程休眠：running() 由服务对象内部原子的运行标志决定；
    // 每秒醒一次，避免空转占满 CPU。真机侧这一句换成 FreeRTOS 的延时函数。
    while (server.running()) std::this_thread::sleep_for(std::chrono::seconds(1));
    return 0;
}

}  // namespace   匿名命名空间到此结束

// ---------------------------------------------------------------------------
// 【语法点 ⑧】命令行参数
//   int argc        → 参数个数（含程序名本身，所以至少为 1）。
//   char** argv     → "指向字符指针的指针"，可当作字符串数组使用：
//                     argv[0] 是程序名，argv[1] 起才是用户参数。
//   std::strcmp(a,b) → C 风格字符串比较，相等返回 0，所以要写 == 0 判断相等。
//   std::atoi(s)     → 把字符串转成 int（不做错误检查，简单场景够用）。
//   (argc >= 3) ? std::atoi(argv[2]) : 9000 → 三目运算符给端口一个默认值。
// ---------------------------------------------------------------------------
int main(int argc, char** argv) {
    if (argc >= 2 && std::strcmp(argv[1], "--serve") == 0) {
        int port = (argc >= 3) ? std::atoi(argv[2]) : 9000;
        return runServe(port);
    }
    if (argc >= 2 && std::strcmp(argv[1], "--tcploopback") == 0) {
        std::printf("提示：TCP 环回请使用 --serve 启动后用上位机/脚本连接验证。\n");
        return runServe(9000);
    }
    // 无参数或未识别参数时，回落为默认的纯内存自检。
    return runSelftest();
}

// ============================================================================
// 【语法点 ⑨】本文件里"主机实现"与"真机（FreeRTOS + LwIP）"的等价点
// 本文件只是验证载体，移植时不改上层逻辑，只换下面三处实现：
//
//   1) 休眠
//        主机：while (server.running()) std::this_thread::sleep_for(std::chrono::seconds(1));
//        真机：while (1) { vTaskDelay(pdMS_TO_TICKS(1000)); }  （或直接让任务阻塞等信号量）
//
//   2) 传输层
//        主机：comm::PosixTcpServer / PosixTcpLink（阻塞 socket + 线程）
//        真机：port/stm32 的 LwIP raw/callback，回调里同样调 commObj->onReceived(d, n)，
//              发送侧改为 tcp_write。通讯对象与其分帧、协议、派发代码完全不动。
//
//   3) 装配
//        主机：host::makeVirtualModule() 造虚拟卡/设备/视觉
//        真机：MotionCardModule/platform/stm32/rtosdev_stm32_platform.cpp 落到板载
//        motor_* / APP_IO_* / g_pressure，
//              由 mdk_integration/app_task_tcp_devctrl.c 里 RTOSDEV_Init() + RTOSDEV_TcpStart(9000) 启动。
//
//   共同点：不论主机还是真机，字节都从 onReceived() 进入，走同一条
//   "分帧 → 协议外壳 → 指令路由 → 指令对象执行 → 卡/设备/视觉接口共同落点 → 回包"链路。
// ============================================================================
