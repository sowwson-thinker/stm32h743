#pragma once

// ============================================================================
// 指令参数绑定器 —— 框架里「JSON -> G5 强类型」的唯一转换点
//
// 位置在通讯边界：TCP 报文外壳仍是 JSON（Func / CmdID / Param），
// 解包拿到 Param 之后立刻经本绑定器转成 DevControlCmdParamBase 派生对象，
// 之后整条命令链只在强类型字段上走，内部不再出现 JSON。
//
// 与 C# 的对应：C# 侧 DevControlCmdExecutorProxy 用反射
// JsonObjConvert.FromJSon<DevControlCmd_Param_Base> 反序列化；C++ 无反射，
// 改为"按 CmdID 显式注册绑定函数"，同样避免静态自注册
// （兼容 armclang -fno-threadsafe-statics）。
//
// 扩展新指令时：定义自己的 _Param 类（见 dev_control_cmd_param.h），
// 再向本绑定器注册一条绑定函数即可；命令层与网络层都不用动。
// ============================================================================

#include <cstddef>
#include <functional>
#include <map>
#include <memory>
#include <string>

#include "CommonModule/json/mini_json.h"
#include "DeviceControlModule/param/dev_control_cmd_param.h"

namespace RTOSDevControlModule {
namespace core {

/// 单条指令的参数绑定函数：JSON 参数对象 -> 强类型参数对象
using DevControlParamBindFn =
    std::function<std::unique_ptr<DevControlCmdParamBase>(const gf::Json&)>;

class DevControlParamBinder {
public:
    /// 注册一条指令的参数绑定函数。
    /// 方法名用 reg：register 是 C++ 保留关键字，不能作成员函数名。
    void reg(const std::string& cmdId, DevControlParamBindFn fn) {
        fns_[cmdId] = std::move(fn);
    }

    bool contains(const std::string& cmdId) const {
        return fns_.find(cmdId) != fns_.end();
    }

    std::size_t count() const { return fns_.size(); }

    /// 按命令 ID 把 JSON 参数绑定成强类型参数对象。
    /// 未注册绑定的命令返回 nullptr（调用方据此报"参数结构未知"）。
    std::unique_ptr<DevControlCmdParamBase> bind(const std::string& cmdId,
                                                 const gf::Json& param) const {
        auto it = fns_.find(cmdId);
        if (it == fns_.end()) {
            return nullptr;
        }
        return it->second(param);
    }

private:
    std::map<std::string, DevControlParamBindFn> fns_;
};

/// 注册内建指令的参数绑定器（与命令注册并列，显式调用一次）。
void registerBuiltinParamBinders(DevControlParamBinder& binder);

}  // namespace core
}  // namespace RTOSDevControlModule
