#include "CommonModule/json/mini_json.h"

#include <cmath>
#include <cstdio>
#include <cstdlib>
#include <cstring>

namespace RTOSDevControlModule {
namespace gf {

Json Json::object() {
    Json j;
    j.type_ = Type::Object;
    return j;
}

Json Json::array() {
    Json j;
    j.type_ = Type::Array;
    return j;
}

void Json::set(const std::string& key, const Json& v) {
    if (type_ != Type::Object) {
        type_ = Type::Object;
        obj_.clear();
    }
    obj_[key] = v;
}

bool Json::has(const std::string& key) const {
    return type_ == Type::Object && obj_.find(key) != obj_.end();
}

const Json* Json::find(const std::string& key) const {
    if (type_ != Type::Object) {
        return nullptr;
    }
    auto it = obj_.find(key);
    return it == obj_.end() ? nullptr : &it->second;
}

std::string Json::getString(const std::string& key, const std::string& def) const {
    const Json* v = find(key);
    return (v && v->isString()) ? v->asString() : def;
}

double Json::getNumber(const std::string& key, double def) const {
    const Json* v = find(key);
    if (!v) {
        return def;
    }
    if (v->isNumber()) {
        return v->asNumber();
    }
    if (v->isString()) {
        return std::strtod(v->asString().c_str(), nullptr);
    }
    if (v->isBool()) {
        return v->asBool() ? 1.0 : 0.0;
    }
    return def;
}

bool Json::getBool(const std::string& key, bool def) const {
    const Json* v = find(key);
    if (!v) {
        return def;
    }
    if (v->isBool()) {
        return v->asBool();
    }
    if (v->isNumber()) {
        return v->asNumber() != 0.0;
    }
    if (v->isString()) {
        const std::string& s = v->asString();
        return s == "true" || s == "True" || s == "1";
    }
    return def;
}

void Json::push(const Json& v) {
    if (type_ != Type::Array) {
        type_ = Type::Array;
        arr_.clear();
    }
    arr_.push_back(v);
}

// ---------------------------------------------------------------------------
// 序列化
// ---------------------------------------------------------------------------

static void escapeString(const std::string& s, std::string& out) {
    out.push_back('"');
    for (char ch : s) {
        switch (ch) {
            case '"': out += "\\\""; break;
            case '\\': out += "\\\\"; break;
            case '\n': out += "\\n"; break;
            case '\r': out += "\\r"; break;
            case '\t': out += "\\t"; break;
            default:
                if (static_cast<unsigned char>(ch) < 0x20) {
                    char buf[8];
                    std::snprintf(buf, sizeof(buf), "\\u%04x", ch);
                    out += buf;
                } else {
                    out.push_back(ch);
                }
        }
    }
    out.push_back('"');
}

static std::string numberToString(double n) {
    char buf[40];
    if (std::isfinite(n) && n == static_cast<double>(static_cast<long long>(n)) &&
        std::fabs(n) < 1e15) {
        std::snprintf(buf, sizeof(buf), "%lld", static_cast<long long>(n));
    } else {
        // %.15g：消除 88.8 等工程数值的二进制浮点尾差，同时保留充足往返精度
        std::snprintf(buf, sizeof(buf), "%.15g", n);
    }
    return buf;
}

static void dumpValue(const Json& j, std::string& out) {
    switch (j.type()) {
        case Json::Type::Null:
            out += "null";
            break;
        case Json::Type::Bool:
            out += j.asBool() ? "true" : "false";
            break;
        case Json::Type::Number:
            out += numberToString(j.asNumber());
            break;
        case Json::Type::String:
            escapeString(j.asString(), out);
            break;
        case Json::Type::Array: {
            out.push_back('[');
            bool first = true;
            for (const Json& e : j.items()) {
                if (!first) {
                    out.push_back(',');
                }
                first = false;
                dumpValue(e, out);
            }
            out.push_back(']');
            break;
        }
        case Json::Type::Object: {
            out.push_back('{');
            bool first = true;
            for (const auto& kv : j.members()) {
                if (!first) {
                    out.push_back(',');
                }
                first = false;
                escapeString(kv.first, out);
                out.push_back(':');
                dumpValue(kv.second, out);
            }
            out.push_back('}');
            break;
        }
    }
}

std::string Json::dump() const {
    std::string out;
    dumpValue(*this, out);
    return out;
}

// ---------------------------------------------------------------------------
// 解析（递归下降）
// ---------------------------------------------------------------------------

namespace {

class Parser {
public:
    explicit Parser(const std::string& text) : s_(text) {}

    bool parse(Json& out) {
        skipWs();
        if (!parseValue(out)) {
            return false;
        }
        skipWs();
        return i_ >= s_.size();
    }

private:
    const std::string& s_;
    std::size_t i_ = 0;

    void skipWs() {
        while (i_ < s_.size() &&
               (s_[i_] == ' ' || s_[i_] == '\t' || s_[i_] == '\n' || s_[i_] == '\r')) {
            ++i_;
        }
    }

    bool parseValue(Json& out) {
        skipWs();
        if (i_ >= s_.size()) {
            return false;
        }
        char c = s_[i_];
        switch (c) {
            case '{': return parseObject(out);
            case '[': return parseArray(out);
            case '"': {
                std::string v;
                if (!parseString(v)) {
                    return false;
                }
                out = Json(v);
                return true;
            }
            case 't':
                if (s_.compare(i_, 4, "true") == 0) {
                    i_ += 4;
                    out = Json(true);
                    return true;
                }
                return false;
            case 'f':
                if (s_.compare(i_, 5, "false") == 0) {
                    i_ += 5;
                    out = Json(false);
                    return true;
                }
                return false;
            case 'n':
                if (s_.compare(i_, 4, "null") == 0) {
                    i_ += 4;
                    out = Json();
                    return true;
                }
                return false;
            default:
                return parseNumber(out);
        }
    }

    bool parseObject(Json& out) {
        out = Json::object();
        ++i_;  // {
        skipWs();
        if (i_ < s_.size() && s_[i_] == '}') {
            ++i_;
            return true;
        }
        while (i_ < s_.size()) {
            skipWs();
            std::string key;
            if (!parseString(key)) {
                return false;
            }
            skipWs();
            if (i_ >= s_.size() || s_[i_] != ':') {
                return false;
            }
            ++i_;
            Json v;
            if (!parseValue(v)) {
                return false;
            }
            out.set(key, v);
            skipWs();
            if (i_ >= s_.size()) {
                return false;
            }
            if (s_[i_] == ',') {
                ++i_;
                continue;
            }
            if (s_[i_] == '}') {
                ++i_;
                return true;
            }
            return false;
        }
        return false;
    }

    bool parseArray(Json& out) {
        out = Json::array();
        ++i_;  // [
        skipWs();
        if (i_ < s_.size() && s_[i_] == ']') {
            ++i_;
            return true;
        }
        while (i_ < s_.size()) {
            Json v;
            if (!parseValue(v)) {
                return false;
            }
            out.push(v);
            skipWs();
            if (i_ >= s_.size()) {
                return false;
            }
            if (s_[i_] == ',') {
                ++i_;
                continue;
            }
            if (s_[i_] == ']') {
                ++i_;
                return true;
            }
            return false;
        }
        return false;
    }

    static int hexVal(char c) {
        if (c >= '0' && c <= '9') return c - '0';
        if (c >= 'a' && c <= 'f') return c - 'a' + 10;
        if (c >= 'A' && c <= 'F') return c - 'A' + 10;
        return -1;
    }

    bool parseString(std::string& out) {
        out.clear();
        if (i_ >= s_.size() || s_[i_] != '"') {
            return false;
        }
        ++i_;
        while (i_ < s_.size()) {
            char c = s_[i_++];
            if (c == '"') {
                return true;
            }
            if (c == '\\') {
                if (i_ >= s_.size()) {
                    return false;
                }
                char e = s_[i_++];
                switch (e) {
                    case '"': out.push_back('"'); break;
                    case '\\': out.push_back('\\'); break;
                    case '/': out.push_back('/'); break;
                    case 'b': out.push_back('\b'); break;
                    case 'f': out.push_back('\f'); break;
                    case 'n': out.push_back('\n'); break;
                    case 'r': out.push_back('\r'); break;
                    case 't': out.push_back('\t'); break;
                    case 'u': {
                        if (i_ + 4 > s_.size()) {
                            return false;
                        }
                        int v = 0;
                        for (int k = 0; k < 4; ++k) {
                            int h = hexVal(s_[i_ + k]);
                            if (h < 0) {
                                return false;
                            }
                            v = (v << 4) | h;
                        }
                        i_ += 4;
                        // BMP 内的字符直接按 UTF-8 编码（不含代理对处理）
                        if (v < 0x80) {
                            out.push_back(static_cast<char>(v));
                        } else if (v < 0x800) {
                            out.push_back(static_cast<char>(0xC0 | (v >> 6)));
                            out.push_back(static_cast<char>(0x80 | (v & 0x3F)));
                        } else {
                            out.push_back(static_cast<char>(0xE0 | (v >> 12)));
                            out.push_back(static_cast<char>(0x80 | ((v >> 6) & 0x3F)));
                            out.push_back(static_cast<char>(0x80 | (v & 0x3F)));
                        }
                        break;
                    }
                    default:
                        return false;
                }
            } else {
                out.push_back(c);
            }
        }
        return false;
    }

    bool parseNumber(Json& out) {
        std::size_t start = i_;
        if (i_ < s_.size() && (s_[i_] == '-' || s_[i_] == '+')) {
            ++i_;
        }
        while (i_ < s_.size() &&
               ((s_[i_] >= '0' && s_[i_] <= '9') || s_[i_] == '.' || s_[i_] == 'e' ||
                s_[i_] == 'E' || s_[i_] == '+' || s_[i_] == '-')) {
            ++i_;
        }
        if (i_ == start) {
            return false;
        }
        out = Json(std::strtod(s_.substr(start, i_ - start).c_str(), nullptr));
        return true;
    }
};

}  // namespace

bool Json::parse(const std::string& text, Json& out) {
    Parser p(text);
    return p.parse(out);
}

}  // namespace gf
}  // namespace RTOSDevControlModule
