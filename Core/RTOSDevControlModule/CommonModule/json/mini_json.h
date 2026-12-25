#pragma once

// 轻量 JSON：无第三方依赖，覆盖本框架需求（浅嵌套对象 / 数组 / 字符串 / 数字 / 布尔）。
// 用于解析上位机下发的命令报文，以及序列化执行结果。
// 如需完整 JSON 能力，可整体替换为 nlohmann/json，接口保持 dump()/parse()。

#include <map>
#include <string>
#include <vector>

namespace RTOSDevControlModule {
namespace gf {

class Json {
public:
    enum class Type { Null, Bool, Number, String, Array, Object };

    Json() : type_(Type::Null) {}
    explicit Json(bool b) : type_(Type::Bool), bool_(b) {}
    explicit Json(double n) : type_(Type::Number), num_(n) {}
    explicit Json(int n) : type_(Type::Number), num_(static_cast<double>(n)) {}
    explicit Json(long long n) : type_(Type::Number), num_(static_cast<double>(n)) {}
    explicit Json(const std::string& s) : type_(Type::String), str_(s) {}
    explicit Json(const char* s) : type_(Type::String), str_(s ? s : "") {}

    static Json object();
    static Json array();

    Type type() const { return type_; }
    bool isNull() const { return type_ == Type::Null; }
    bool isObject() const { return type_ == Type::Object; }
    bool isArray() const { return type_ == Type::Array; }
    bool isString() const { return type_ == Type::String; }
    bool isNumber() const { return type_ == Type::Number; }
    bool isBool() const { return type_ == Type::Bool; }

    // ---- 对象访问 ----
    void set(const std::string& key, const Json& v);
    bool has(const std::string& key) const;
    const Json* find(const std::string& key) const;
    std::string getString(const std::string& key, const std::string& def = std::string()) const;
    double getNumber(const std::string& key, double def = 0.0) const;
    bool getBool(const std::string& key, bool def = false) const;
    const std::map<std::string, Json>& members() const { return obj_; }

    // ---- 数组访问 ----
    void push(const Json& v);
    std::size_t size() const { return arr_.size(); }
    const Json& at(std::size_t i) const { return arr_.at(i); }
    const std::vector<Json>& items() const { return arr_; }

    // ---- 标量取值 ----
    const std::string& asString() const { return str_; }
    double asNumber() const { return num_; }
    bool asBool() const { return bool_; }

    // ---- 序列化 / 反序列化 ----
    std::string dump() const;
    static bool parse(const std::string& text, Json& out);

private:
    Type type_;
    bool bool_ = false;
    double num_ = 0.0;
    std::string str_;
    std::vector<Json> arr_;
    std::map<std::string, Json> obj_;
};

}  // namespace gf
}  // namespace RTOSDevControlModule
