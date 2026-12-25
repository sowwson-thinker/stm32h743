#pragma once

// ============================================================================
// 设备控制指令强类型响应 —— 1:1 对应 G5 的 DevControlCmd_Response_Base 派生类
//
//   GKG.Robot/CategoryBasicDevControl/DevControlCmdResponseCategoryBasic.cs
//   GKG.Robot/CategoryADevControl/DevControlCmdResponseCategoryA.cs
//
// 与参数层对称：命令链内部只写强类型字段（result / errorMsg / 各业务字段），
// 只有在协议边界（网络层回包那一刻）才把它序列化成 JsResult 内层 JSON：
//   { "Result": "0", "data": "", "errorMsg": "", ...业务字段... }
//
// 序列化放在本层，是因为它是"强类型 -> 线上 JSON"的唯一出口；命令实现里
// 不再出现任何 JSON / 键值字符串表的读写。
// ============================================================================

#include <string>

#include "CommonModule/json/mini_json.h"

namespace RTOSDevControlModule {
namespace core {

/// 设备控制指令响应基类，对应 C# DevControlCmd_Response_Base。
/// result 对应 G5 的 Result（"0" 成功 / "-1" 失败，线上仍是字符串）。
class DevControlCmdResponseBase {
public:
    virtual ~DevControlCmdResponseBase() = default;

    int result = 0;          // 0 = 成功，非 0 = 失败（对应 Result）
    std::string errorMsg;    // 失败原因（对应 errorMsg）
    std::string data;        // 附加数据（对应 data）

    void setOK(const std::string& d = std::string()) {
        result = 0;
        errorMsg.clear();
        data = d;
    }
    void setError(const std::string& msg, int code = -1) {
        result = code;
        errorMsg = msg;
    }
    bool ok() const { return result == 0; }

    /// 派生响应在此追加自己的业务字段（只在协议出口被调用一次）。
    virtual void writeFields(gf::Json& /*jsResult*/) const {}

    /// 序列化为 JsResult 内层 JSON 字符串（协议出口使用）。
    std::string toJsResultString() const {
        gf::Json o = gf::Json::object();
        o.set("Result", gf::Json(std::to_string(result)));
        o.set("data", gf::Json(data));
        o.set("errorMsg", gf::Json(errorMsg));
        writeFields(o);
        return o.dump();
    }
};

/// 业务字段按现有约定写：布尔用字符串 "true"/"false"，计数用数字。
inline void writeBoolField(gf::Json& o, const std::string& key, bool v) {
    o.set(key, gf::Json(v ? "true" : "false"));
}

// ---------------------------------------------------------------------------
// 单轴 / 插补响应
// ---------------------------------------------------------------------------

/// 单轴回零响应，对应 SingleAxisGoHome_Response（内层 AxisHomeCommandResponse）
class SingleAxisGoHome_Response : public DevControlCmdResponseBase {
public:
    int responseResult = 0;  // 卡驱动回零返回码
    void writeFields(gf::Json& o) const override { o.set("ResponseResult", gf::Json(responseResult)); }
};

/// 单轴绝对移动响应，对应 SingleAxisAbsoluteMove_Response
class SingleAxisAbsoluteMove_Response : public DevControlCmdResponseBase {
public:
    int responseResult = 0;  // 卡驱动返回码
    void writeFields(gf::Json& o) const override { o.set("ResponseResult", gf::Json(responseResult)); }
};

/// 单轴相对移动响应，对应 SingleAxisRelativeMove_Response
class SingleAxisRelativeMove_Response : public DevControlCmdResponseBase {
public:
    int responseResult = 0;
    void writeFields(gf::Json& o) const override { o.set("ResponseResult", gf::Json(responseResult)); }
};

/// 单轴连续移动响应，对应 SingleAxisVelocityMove_Response
class SingleAxisVelocityMove_Response : public DevControlCmdResponseBase {
public:
    int responseResult = 0;
    void writeFields(gf::Json& o) const override { o.set("ResponseResult", gf::Json(responseResult)); }
};

/// 单轴停止响应，对应 SingleAxisStop_Response
class SingleAxisStop_Response : public DevControlCmdResponseBase {
public:
    int responseResult = 0;
    void writeFields(gf::Json& o) const override { o.set("ResponseResult", gf::Json(responseResult)); }
};

/// 两轴直线插补响应，对应 TwoAxisLinearInterpolation_Response
class TwoAxisLinearInterpolation_Response : public DevControlCmdResponseBase {
public:
    int responseResult = 0;
    void writeFields(gf::Json& o) const override { o.set("ResponseResult", gf::Json(responseResult)); }
};

/// 两轴圆弧插补响应，对应 TwoAxisCircularInterpolation_Response
class TwoAxisCircularInterpolation_Response : public DevControlCmdResponseBase {
public:
    int responseResult = 0;
    void writeFields(gf::Json& o) const override { o.set("ResponseResult", gf::Json(responseResult)); }
};

/// 三轴直线插补响应，对应 ThreeAxisLinearInterpolation_Response
class ThreeAxisLinearInterpolation_Response : public DevControlCmdResponseBase {
public:
    int responseResult = 0;
    void writeFields(gf::Json& o) const override { o.set("ResponseResult", gf::Json(responseResult)); }
};

/// 三轴圆弧插补响应，对应 ThreeAxisCircularInterpolation_Response
class ThreeAxisCircularInterpolation_Response : public DevControlCmdResponseBase {
public:
    int responseResult = 0;
    void writeFields(gf::Json& o) const override { o.set("ResponseResult", gf::Json(responseResult)); }
};

// ---------------------------------------------------------------------------
// 视觉响应（10 条，G5 里多数为空响应）
// ---------------------------------------------------------------------------

class SearchMark_Response : public DevControlCmdResponseBase {
public:
    double offsetX = 0.0;
    double offsetY = 0.0;
    double angle = 0.0;
    void writeFields(gf::Json& o) const override {
        o.set("OffsetX", gf::Json(offsetX));
        o.set("OffsetY", gf::Json(offsetY));
        o.set("Angle", gf::Json(angle));
    }
};

class CalibrateFor9Pt_Response : public DevControlCmdResponseBase {};
class CalibForFlying_Response : public DevControlCmdResponseBase {};
class CoordinateTransform_Response : public DevControlCmdResponseBase {};
class CreateModel_Response : public DevControlCmdResponseBase {};
class GrabOne_Response : public DevControlCmdResponseBase {};

/// 飞行拍摄结果响应
class GetFlyingRst_Response : public DevControlCmdResponseBase {
public:
    double offsetX = 0.0;
    double offsetY = 0.0;
    double angle = 0.0;
    void writeFields(gf::Json& o) const override {
        o.set("OffsetX", gf::Json(offsetX));
        o.set("OffsetY", gf::Json(offsetY));
        o.set("Angle", gf::Json(angle));
    }
};

class ScanCode_Response : public DevControlCmdResponseBase {
public:
    std::string code;
    void writeFields(gf::Json& o) const override { o.set("Code", gf::Json(code)); }
};
class SearchBlob_Response : public DevControlCmdResponseBase {};
class SetIOInstance_Response : public DevControlCmdResponseBase {};

// ---------------------------------------------------------------------------
// IO / RFID 响应
// ---------------------------------------------------------------------------

/// 输出置位响应，对应 SetIOOutput_Response
class SetIOOutput_Response : public DevControlCmdResponseBase {};

/// 输入读取响应，对应 GetIOInput_Response
class GetIOInput_Response : public DevControlCmdResponseBase {
public:
    bool level = false;
    void writeFields(gf::Json& o) const override { writeBoolField(o, "Level", level); }
};

/// 输入等待响应，对应 WaitIOInput_Response
class WaitIOInput_Response : public DevControlCmdResponseBase {
public:
    bool isMatched = false;  // 是否等到期望电平（超时不算驱动错误）
    bool lastLevel = false;  // 最后一次读到的电平
    void writeFields(gf::Json& o) const override {
        writeBoolField(o, "IsMatched", isMatched);
        writeBoolField(o, "LastLevel", lastLevel);
    }
};

class ConnectRFID_Response : public DevControlCmdResponseBase {};
class ReadRFID_Response : public DevControlCmdResponseBase {};
class WriteRFID_Response : public DevControlCmdResponseBase {};

// ---------------------------------------------------------------------------
// CategoryA 响应
// ---------------------------------------------------------------------------

class ContinuousInterpolationMotion_Response : public DevControlCmdResponseBase {};
class PositionComparison2D_Response : public DevControlCmdResponseBase {};
class ManualPositionComparison_Response : public DevControlCmdResponseBase {};
class StopPositionComparison_Response : public DevControlCmdResponseBase {};

// ---------------------------------------------------------------------------
// 系统配置响应
// ---------------------------------------------------------------------------

class RegisterMotionCard_Response : public DevControlCmdResponseBase {};
class RegisterDevice_Response : public DevControlCmdResponseBase {};
class RegisterVision_Response : public DevControlCmdResponseBase {};

/// 查询电气拓扑响应（只读诊断）
class QueryElectricalTopology_Response : public DevControlCmdResponseBase {
public:
    int cardCount = 0;
    int deviceCount = 0;
    int visionCount = 0;
    void writeFields(gf::Json& o) const override {
        o.set("CardCount", gf::Json(cardCount));
        o.set("DeviceCount", gf::Json(deviceCount));
        o.set("VisionCount", gf::Json(visionCount));
    }
};

}  // namespace core
}  // namespace RTOSDevControlModule
