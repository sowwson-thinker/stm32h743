#pragma once

// 设备控制通讯协议 —— 报文外壳，对应 C# CallForMMProcessCommand / DevControlCmdExecutorProxy。
//
// 请求（JSON 对象）：
//   { "Func": "ExecCmd", "CmdID": "RtCmdAbsoluteMove", "Param": { ... } }
//   Func 取值：Open / Close / ExecCmd（大小写不敏感）。
// 响应（JSON 对象）：
//   { "Success": true, "ErrCode": 0, "JsResult": "{ ...Result/data/errorMsg... }" }
//
// JsResult 内层由命令执行对象给出的"强类型响应对象"序列化而来
// （core::DevControlCmdResponseBase::toJsResultString），其结构：
//   { "Result": "0", "data": "...", "errorMsg": "", ...业务字段... }
//
// 形态转换只在通讯边界做一次：
//   进：Param 的 JSON 经 DevControlParamBinder 绑定成 G5 强类型 *_Param；
//   出：强类型 *_Response 序列化成上面的 JsResult。
// 命令链内部（插件 -> 指令 -> 卡驱动共同落点）只在强类型字段上读写，不出现 JSON。

#include <atomic>
#include <string>

#include "DeviceControlModule/app/dev_control_module_mng.h"
#include "CommonModule/json/mini_json.h"

namespace RTOSDevControlModule {
namespace comm {

class CommProtocol {
public:
    explicit CommProtocol(app::DevControlModuleMng* module) : module_(module) {}

    // 轻量预判命令 ID：不执行命令，只从负载里取出 CmdID。
    // Open/Close 等无 CmdID 的帧返回空串；解析失败也返回空串。
    // 供执行分级使用（阻塞型运动命令 -> 交给命令任务）。
    static std::string peekCmdId(const std::string& payload) {
        gf::Json req;
        if (!gf::Json::parse(payload, req) || !req.isObject()) return std::string();
        if (!req.has("CmdID")) return std::string();
        return req.getString("CmdID", "");
    }

    // 处理一帧已脱壳的 JSON 文本，返回响应负载（不含长度前缀）。
    std::string handlePayload(const std::string& payload) {
        gf::Json req;
        if (!gf::Json::parse(payload, req) || !req.isObject()) {
            return envelope(false, -1, jsError("报文不是合法JSON对象"));
        }

        std::string func = req.getString("Func", "ExecCmd");
        std::string funcLower = toLower(func);
        if (funcLower.empty()) funcLower = "execcmd";

        std::string handle;
        if (req.has("Handle")) handle = req.getString("Handle", "");

        if (funcLower == "open") {
            clientOpen_ = true;
            return envelope(true, 0, jsSimple("0", "open", ""));
        }
        if (funcLower == "close") {
            clientOpen_ = false;
            return envelope(true, 0, jsSimple("0", "close", ""));
        }

        // 默认按 ExecCmd 处理
        if (!clientOpen_) {
            // 宽容处理：未 open 也允许直接执行（仿真/单命令场景），仅记录状态。
        }

        std::string cmdId = req.getString("CmdID", "");
        if (cmdId.empty()) {
            return envelope(false, -2, jsError("缺少CmdID"));
        }

        gf::Json param = req.has("Param") ? *req.find("Param") : gf::Json::object();
        std::string jsResult;
        if (module_ && module_->executor()) {
            jsResult = module_->dispatch(cmdId, param);
        } else {
            jsResult = jsError("设备控制模块未初始化");
        }

        // 从 JsResult 解析 Result 以决定 Success/ErrCode
        bool success = true;
        int errCode = 0;
        gf::Json rj;
        if (gf::Json::parse(jsResult, rj) && rj.isObject()) {
            std::string result = rj.getString("Result", "0");
            if (result != "0" && !result.empty()) {
                success = false;
                errCode = std::atoi(result.c_str());
                if (errCode == 0) errCode = -3;
            }
        }
        return envelope(success, errCode, jsResult);
    }

private:
    static std::string toLower(std::string s) {
        for (char& c : s) {
            if (c >= 'A' && c <= 'Z') c = static_cast<char>(c - 'A' + 'a');
        }
        return s;
    }

    // envelope: 外层 Success/ErrCode/JsResult
    static std::string envelope(bool success, int errCode, const std::string& jsResult) {
        gf::Json resp = gf::Json::object();
        resp.set("Success", gf::Json(success));
        resp.set("ErrCode", gf::Json(errCode));
        // JsResult 是"字符串化的 JSON"，与 C# 一致（前端再二次反序列化）
        resp.set("JsResult", gf::Json(jsResult));
        return resp.dump();
    }

    static std::string jsSimple(const std::string& result,
                                const std::string& data,
                                const std::string& err) {
        gf::Json o = gf::Json::object();
        o.set("Result", gf::Json(result));
        o.set("data", gf::Json(data));
        o.set("errorMsg", gf::Json(err));
        return o.dump();
    }
    static std::string jsError(const std::string& msg) {
        return jsSimple("-1", "", msg);
    }

    app::DevControlModuleMng* module_;
    std::atomic<bool> clientOpen_{false};
};

}  // namespace comm
}  // namespace RTOSDevControlModule
