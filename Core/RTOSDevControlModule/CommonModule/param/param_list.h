#pragma once

// 对应 C# 侧：
//   RTOS.GFBaseTypeParamValueList / RtosBaseValue / GFBaseTypeParamValue
//   RTOS.ImeIOT.Server.Kernel.GFBaseTypeParamValueListExtend（SetOK / SetError / TryGetXxx）
//
// 上位机下发的命令参数与设备返回的执行结果都用它承载：内部统一按字符串保存，
// 读取时按目标类型转换，避免强类型结构在跨端协议里的版本耦合。

#include <string>
#include <utility>
#include <vector>

#include "CommonModule/json/mini_json.h"

namespace RTOSDevControlModule {
namespace gf {

/// 对应 RtosBaseValue：以字符串承载单个值
class BaseValue {
public:
    BaseValue() = default;
    explicit BaseValue(std::string v) : text_(std::move(v)) {}
    explicit BaseValue(double d);
    explicit BaseValue(bool b);
    explicit BaseValue(int i);

    const std::string& text() const { return text_; }
    std::string toString() const { return text_; }

private:
    std::string text_;
};

/// 参数/结果值列表
class ParamValueList {
public:
    ParamValueList() = default;
    explicit ParamValueList(const Json& obj);

    void add(const std::string& key, const std::string& value);
    void set(const std::string& key, const std::string& value);
    const std::string* find(const std::string& key) const;
    bool has(const std::string& key) const { return find(key) != nullptr; }

    std::string getString(const std::string& key) const;
    bool tryGetString(const std::string& key, std::string& out) const;
    bool tryGetInt(const std::string& key, int& out) const;
    bool tryGetLong(const std::string& key, long long& out) const;
    bool tryGetDouble(const std::string& key, double& out) const;
    bool tryGetBool(const std::string& key, bool& out) const;
    /// 对应 TryGetGuid：只要是非空字符串即视为有效（GUID 以字符串形式承载）
    bool tryGetGuid(const std::string& key, std::string& out) const;

    bool empty() const { return items_.empty(); }
    const std::vector<std::pair<std::string, std::string>>& items() const { return items_; }

    // ---- 结果辅助（对应 GFBaseTypeParamValueListExtend）----
    void setDefault();
    void setOK(const std::string& data = std::string());
    void setError(const std::string& msg, const std::string& resultCode = "-1");

    Json toJson() const;
    std::string toJsonString() const;

private:
    std::vector<std::pair<std::string, std::string>> items_;
};

}  // namespace gf
}  // namespace RTOSDevControlModule
