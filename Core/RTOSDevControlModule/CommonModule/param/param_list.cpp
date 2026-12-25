#include "CommonModule/param/param_list.h"

#include <cctype>
#include <cstdio>
#include <cstdlib>

namespace RTOSDevControlModule {
namespace gf {

BaseValue::BaseValue(double d) {
    char buf[40];
    if (d == static_cast<double>(static_cast<long long>(d))) {
        std::snprintf(buf, sizeof(buf), "%lld", static_cast<long long>(d));
    } else {
        std::snprintf(buf, sizeof(buf), "%g", d);
    }
    text_ = buf;
}

BaseValue::BaseValue(bool b) : text_(b ? "true" : "false") {}

BaseValue::BaseValue(int i) {
    char buf[16];
    std::snprintf(buf, sizeof(buf), "%d", i);
    text_ = buf;
}

ParamValueList::ParamValueList(const Json& obj) {
    if (!obj.isObject()) {
        return;
    }
    for (const auto& kv : obj.members()) {
        const Json& v = kv.second;
        if (v.isString()) {
            items_.emplace_back(kv.first, v.asString());
        } else if (v.isNumber()) {
            char buf[40];
            double n = v.asNumber();
            if (n == static_cast<double>(static_cast<long long>(n))) {
                std::snprintf(buf, sizeof(buf), "%lld", static_cast<long long>(n));
            } else {
                std::snprintf(buf, sizeof(buf), "%g", n);
            }
            items_.emplace_back(kv.first, buf);
        } else if (v.isBool()) {
            items_.emplace_back(kv.first, v.asBool() ? "true" : "false");
        } else if (v.isNull()) {
            items_.emplace_back(kv.first, "");
        } else {
            items_.emplace_back(kv.first, v.dump());
        }
    }
}

void ParamValueList::add(const std::string& key, const std::string& value) {
    items_.emplace_back(key, value);
}

void ParamValueList::set(const std::string& key, const std::string& value) {
    for (auto& kv : items_) {
        if (kv.first == key) {
            kv.second = value;
            return;
        }
    }
    items_.emplace_back(key, value);
}

const std::string* ParamValueList::find(const std::string& key) const {
    for (const auto& kv : items_) {
        if (kv.first == key) {
            return &kv.second;
        }
    }
    return nullptr;
}

std::string ParamValueList::getString(const std::string& key) const {
    const std::string* v = find(key);
    return v ? *v : std::string();
}

bool ParamValueList::tryGetString(const std::string& key, std::string& out) const {
    const std::string* v = find(key);
    if (!v || v->empty()) {
        return false;
    }
    out = *v;
    return true;
}

bool ParamValueList::tryGetLong(const std::string& key, long long& out) const {
    const std::string* v = find(key);
    if (!v || v->empty()) {
        return false;
    }
    char* end = nullptr;
    long long n = std::strtoll(v->c_str(), &end, 10);
    if (end == v->c_str() || (end && *end != '\0' && !std::isspace(static_cast<unsigned char>(*end)))) {
        return false;
    }
    out = n;
    return true;
}

bool ParamValueList::tryGetInt(const std::string& key, int& out) const {
    long long n = 0;
    if (!tryGetLong(key, n)) {
        return false;
    }
    out = static_cast<int>(n);
    return true;
}

bool ParamValueList::tryGetDouble(const std::string& key, double& out) const {
    const std::string* v = find(key);
    if (!v || v->empty()) {
        return false;
    }
    char* end = nullptr;
    double n = std::strtod(v->c_str(), &end);
    if (end == v->c_str() || (end && *end != '\0' && !std::isspace(static_cast<unsigned char>(*end)))) {
        return false;
    }
    out = n;
    return true;
}

bool ParamValueList::tryGetBool(const std::string& key, bool& out) const {
    const std::string* v = find(key);
    if (!v || v->empty()) {
        return false;
    }
    if (*v == "true" || *v == "True" || *v == "TRUE" || *v == "1") {
        out = true;
        return true;
    }
    if (*v == "false" || *v == "False" || *v == "FALSE" || *v == "0") {
        out = false;
        return true;
    }
    return false;
}

bool ParamValueList::tryGetGuid(const std::string& key, std::string& out) const {
    const std::string* v = find(key);
    if (!v || v->empty()) {
        return false;
    }
    out = *v;
    return true;
}

void ParamValueList::setDefault() {
    set("Result", "0");
    set("errorMsg", "");
    set("data", "");
}

void ParamValueList::setOK(const std::string& data) {
    set("Result", "0");
    set("errorMsg", "");
    set("data", data);
}

void ParamValueList::setError(const std::string& msg, const std::string& resultCode) {
    set("Result", resultCode.empty() ? "-1" : resultCode);
    set("errorMsg", msg);
}

namespace {

bool isNumeric(const std::string& s) {
    if (s.empty()) {
        return false;
    }
    char* end = nullptr;
    std::strtod(s.c_str(), &end);
    return end && *end == '\0';
}

}  // namespace

Json ParamValueList::toJson() const {
    Json obj = Json::object();
    for (const auto& kv : items_) {
        // Result 是状态码（C# 原义为字符串 "0"/"-1"），必须保持字符串，
        // 协议层据此判定 Success/ErrCode；其余数值型业务值按 JSON number 输出。
        if (kv.first == "Result") {
            obj.set(kv.first, Json(kv.second));
        } else if (isNumeric(kv.second)) {
            obj.set(kv.first, Json(std::strtod(kv.second.c_str(), nullptr)));
        } else {
            obj.set(kv.first, Json(kv.second));
        }
    }
    return obj;
}

std::string ParamValueList::toJsonString() const {
    return toJson().dump();
}

}  // namespace gf
}  // namespace RTOSDevControlModule
