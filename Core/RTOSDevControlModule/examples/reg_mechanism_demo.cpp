// ============================================================================
// 注册机制最小复现：把"命令 ID 如何进表"的每一步打印出来
//   与工程真实代码同构，只是把命令对象与执行体简化到最小。
//   真实工程里命令对象是"强类型参数进、强类型响应出"（idev_control_cmd.h），
//   插件表之外还有一张参数绑定器（负责把报文 JSON 转成 *_Param）；本示例为
//   突出注册动作，把这两处都省略了。
//   编译运行： g++ -std=c++17 -Wall -Wextra -Werror reg_mechanism_demo.cpp -o demo && ./demo
// ============================================================================

#include <functional>
#include <iomanip>
#include <iostream>
#include <map>
#include <memory>
#include <string>

namespace RTOSDevControlModule {
namespace core {

// ---- 1. 命令 ID 常量表（对应 dev_control_cmd_ids.h）-----------------------
struct DevControlCmdIDs {
    static constexpr const char* SingleAxisGoHome       = "SingleAxisGoHome";
    static constexpr const char* SingleAxisAbsoluteMove = "SingleAxisAbsoluteMove";
    static constexpr const char* SingleAxisRelativeMove = "SingleAxisRelativeMove";
};

// ---- 2. 命令统一接口（对应 idev_control_cmd.h）----------------------------
class IDevControlCmd {
public:
    virtual ~IDevControlCmd() = default;
    virtual std::string cmdId() const = 0;
    virtual void execute() = 0;
};

// ---- 3. 具体命令类：只有"自报 ID"和"干活"两件事 --------------------------
class CmdSingleAxisAbsoluteMove : public IDevControlCmd {
public:
    CmdSingleAxisAbsoluteMove() {
        std::cout << "      [构造临时对象] CmdSingleAxisAbsoluteMove{} 已创建\n";
    }
    std::string cmdId() const override { return DevControlCmdIDs::SingleAxisAbsoluteMove; }
    void execute() override { std::cout << "      -> 落卡：absoluteMove + waitAxisStop\n"; }
};

class CmdSingleAxisRelativeMove : public IDevControlCmd {
public:
    std::string cmdId() const override { return DevControlCmdIDs::SingleAxisRelativeMove; }
    void execute() override { std::cout << "      -> 落卡：relativeMove + waitAxisStop\n"; }
};

class CmdSingleAxisGoHome : public IDevControlCmd {
public:
    std::string cmdId() const override { return DevControlCmdIDs::SingleAxisGoHome; }
    void execute() override { std::cout << "      -> 落卡：home + waitAxisStop\n"; }
};

// ---- 4. 插件管理对象（对应 dev_control_cmd_plugin_manager.h 逐行同构）----
using DevControlCmdFactory = std::function<std::unique_ptr<IDevControlCmd>()>;

class DevControlCmdPluginManager {
public:
    void registerCmd(const std::string& cmdId, DevControlCmdFactory factory) {
        std::cout << "      写入前：表内有 " << factories_.size() << " 条\n";

        // ★ 就是这一行完成"注册"：键=字符串 ID，值=工厂闭包
        factories_[cmdId] = std::move(factory);

        std::cout << "      写入后：表内有 " << factories_.size() << " 条\n";
        dump();
    }

    std::unique_ptr<IDevControlCmd> create(const std::string& cmdId) const {
        auto it = factories_.find(cmdId);
        if (it == factories_.end()) return nullptr;
        return it->second();
    }

    void dump() const {
        std::cout << "      ┌ 表内容 ─────────────────────────────\n";
        for (const auto& kv : factories_) {
            std::cout << "      │ [" << kv.first << "]  ->  工厂闭包 "
                      << (kv.second ? "(可调用)" : "(空)") << "\n";
        }
        std::cout << "      └ 共 " << factories_.size() << " 条\n";
    }

private:
    std::map<std::string, DevControlCmdFactory> factories_;  // ★ 唯一存储位置
};

// ---- 5. 注册模板（对应 motion.cpp 的 reg<T>，逐行同构）--------------------
template <typename T>
void reg(DevControlCmdPluginManager& pm) {
    std::cout << "  调用 reg<" << typeid(T).name() << ">(pm)\n";  // 仅为演示打印
    std::cout << "    第1步 执行 T{}.cmdId() —— 造临时对象问 ID\n";
    std::string id = T{}.cmdId();
    std::cout << "          取到 ID = \"" << id << "\"（临时对象随后销毁）\n";
    std::cout << "    第2步 构造 lambda 工厂（此时不 new，只是把造法包起来）\n";
    pm.registerCmd(id, []() -> std::unique_ptr<IDevControlCmd> {
        std::cout << "        [工厂被调用] make_unique<T>() 开始造对象\n";
        return std::make_unique<T>();
    });
    std::cout << "    第3步 注册完成\n";
}

void registerMotionCommands(DevControlCmdPluginManager& pm) {
    reg<CmdSingleAxisAbsoluteMove>(pm);
    reg<CmdSingleAxisRelativeMove>(pm);
    reg<CmdSingleAxisGoHome>(pm);
}

}  // namespace core
}  // namespace RTOSDevControlModule

int main() {
    using namespace RTOSDevControlModule::core;

    DevControlCmdPluginManager pm;

    std::cout << "=== 阶段一：装配期注册（对应 init() -> registerBuiltinCommands）===\n\n";
    registerMotionCommands(pm);

    std::cout << "\n=== 阶段二：注册结束后先看一眼表 ===\n";
    pm.dump();

    std::cout << "\n=== 阶段三：派发期按 ID 查表造对象（对应 create()）===\n";
    const char* wire = "SingleAxisAbsoluteMove";  // 上位机报文里的 CmdID
    std::cout << "收到报文 CmdID = \"" << wire << "\"\n";
    auto cmd = pm.create(wire);
    if (!cmd) {
        std::cout << "create() 返回 nullptr —— 该 ID 未注册\n";
    } else {
        std::cout << "create() 返回对象，其 cmdId() = \"" << cmd->cmdId() << "\"\n";
        cmd->execute();
    }

    std::cout << "\n=== 阶段四：未注册的 ID ===\n";
    auto none = pm.create("NotRegisteredCmd");
    std::cout << "create(\"NotRegisteredCmd\") "
              << (none ? "返回对象" : "返回 nullptr") << "\n";

    return 0;
}
