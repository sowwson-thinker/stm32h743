#include "DeviceControlModule/param/dev_control_param_binder.h"

// ============================================================================
// 内建指令的参数绑定实现（33 条：G5 业务指令 29 条 + 系统配置 3 条 + 诊断 1 条）
//
// 兼容两种下发写法，避免上位机因改造而失配：
//   1) G5 强类型嵌套写法：{ "CommandParam": { "LogicAxis": "...", ... } }
//   2) 历史展平写法：参数键直接放在 Param 顶层
// 读取一律"先内层、后顶层"，两种写法都能落到同一组强类型字段。
//
// 必填校验放这里而非命令实现：等价于 C# 反射反序列化失败——一旦缺必填字段，
// 就把原因写进 param.bindError，执行层统一回错误，指令里只处理业务语义。
// ============================================================================

#include <cstdint>
#include <cstdlib>
#include <memory>
#include <string>
#include <utility>
#include <vector>

#include "DeviceControlModule/core/dev_control_cmd_ids.h"

namespace RTOSDevControlModule {
namespace core {

namespace {

/// 参数视图：把"内层 CommandParam / 顶层展平"两种写法统一成同一次字段读取。
class ParamView {
public:
    explicit ParamView(const gf::Json& param)
        : flat_(param),
          inner_(nullptr) {
        const gf::Json* inner = param.find("CommandParam");
        if (inner && inner->isObject()) {
            inner_ = inner;
        }
    }

    std::string str(const char* key) const {
        if (inner_ && inner_->has(key)) {
            return inner_->getString(key, std::string());
        }
        return flat_.getString(key, std::string());
    }

    double num(const char* key, double def = 0.0) const {
        if (inner_ && inner_->has(key)) {
            return inner_->getNumber(key, def);
        }
        return flat_.getNumber(key, def);
    }

    int i32(const char* key, int def = 0) const {
        return static_cast<int>(num(key, static_cast<double>(def)));
    }

    bool boolean(const char* key, bool def = false) const {
        if (inner_ && inner_->has(key)) {
            return inner_->getBool(key, def);
        }
        return flat_.getBool(key, def);
    }

    bool hasTop(const char* key) const { return flat_.has(key); }
    bool has(const char* key) const {
        return (inner_ && inner_->has(key)) || flat_.has(key);
    }
    std::string topStr(const char* key) const { return flat_.getString(key, std::string()); }
    const gf::Json* top(const char* key) const { return flat_.find(key); }

    /// 取数组：优先内层，其次顶层
    const gf::Json* arr(const char* key) const {
        if (inner_ && inner_->has(key)) {
            const gf::Json* v = inner_->find(key);
            if (v && v->isArray()) {
                return v;
            }
        }
        const gf::Json* v = flat_.find(key);
        return (v && v->isArray()) ? v : nullptr;
    }

private:
    const gf::Json& flat_;
    const gf::Json* inner_;
};

/// 读字符串数组；数组缺失时兼容 "前缀0/前缀1..." 逐个展开的历史写法。
std::vector<std::string> strArray(const ParamView& v, const char* key, const char* flatPrefix) {
    std::vector<std::string> out;
    const gf::Json* a = v.arr(key);
    if (a) {
        for (std::size_t i = 0; i < a->size(); ++i) {
            const gf::Json& e = a->at(i);
            out.push_back(e.isString() ? e.asString() : std::string());
        }
        return out;
    }
    for (int i = 0; i < 8; ++i) {
        std::string k = std::string(flatPrefix) + std::to_string(i);
        if (!v.hasTop(k.c_str())) break;
        out.push_back(v.topStr(k.c_str()));
    }
    return out;
}

/// 读数值数组；数组缺失时兼容 "前缀0/前缀1..." 逐个展开的历史写法。
std::vector<double> numArray(const ParamView& v, const char* key, const char* flatPrefix) {
    std::vector<double> out;
    const gf::Json* a = v.arr(key);
    if (a) {
        for (std::size_t i = 0; i < a->size(); ++i) {
            const gf::Json& e = a->at(i);
            if (e.isNumber()) {
                out.push_back(e.asNumber());
            } else if (e.isString()) {
                out.push_back(std::strtod(e.asString().c_str(), nullptr));
            } else {
                out.push_back(0.0);
            }
        }
        return out;
    }
    for (int i = 0; i < 8; ++i) {
        std::string k = std::string(flatPrefix) + std::to_string(i);
        if (!v.hasTop(k.c_str())) break;
        const gf::Json* e = v.top(k.c_str());
        if (e && e->isNumber()) {
            out.push_back(e->asNumber());
        } else {
            out.push_back(v.num(k.c_str(), 0.0));
        }
    }
    return out;
}

/// 读整数数组（注册指令的物理轴号表）
std::vector<int> intArray(const ParamView& v, const char* key, const char* flatPrefix) {
    std::vector<int> out;
    const gf::Json* a = v.arr(key);
    if (a) {
        for (std::size_t i = 0; i < a->size(); ++i) {
            out.push_back(static_cast<int>(a->at(i).isNumber() ? a->at(i).asNumber() : 0.0));
        }
        return out;
    }
    for (int i = 0; i < 8; ++i) {
        std::string k = std::string(flatPrefix) + std::to_string(i);
        if (!v.hasTop(k.c_str())) break;
        out.push_back(static_cast<int>(v.num(k.c_str(), 0.0)));
    }
    return out;
}

// ---- 必填校验：只记第一条，后续不再覆盖 ----
void requireValue(DevControlCmdParamBase& p, bool ok, const char* msg) {
    if (p.bindError.empty() && !ok) {
        p.bindError = msg;
    }
}

/// 装填多轴插补公共字段，并校验轴数/位置数一致。
void fillInterpolation(ParamView& v, MultiAxisInterpolationParamBase& cp,
                       DevControlCmdParamBase& p) {
    cp.coordinateSystemNo = v.i32("CoordinateSystemNo", 0);
    cp.axisGuids = strArray(v, "AxisGuids", "Axis");
    cp.targetPosition = numArray(v, "TargetPosition", "Pos");
    cp.speed = v.num("Speed", 0.0);
    cp.acceleration = v.num("Acceleration", 0.0);

    requireValue(p, cp.axisGuids.size() >= 2, "插补轴数不足（至少需要2轴）");
    requireValue(p, cp.targetPosition.size() == cp.axisGuids.size(),
                 "TargetPosition 数量与轴数不一致");
}

}  // namespace

void registerBuiltinParamBinders(DevControlParamBinder& b) {
    // ------------------------------------------------------------------
    // 单轴（5 条）
    // ------------------------------------------------------------------
    b.reg(DevControlCmdIDs::SingleAxisGoHome, [](const gf::Json& p) {
        auto sp = std::make_unique<SingleAxisGoHome_Param>();
        ParamView v(p);
        sp->axisGuid = v.topStr("AxisGuid");        // G5：SingleAxisGoHome_Param.AxisGuid
        if (sp->axisGuid.empty()) {
            sp->axisGuid = v.str("LogicAxis");      // 兼容历史写法
        }
        requireValue(*sp, !sp->axisGuid.empty(), "缺少参数LogicAxis（逻辑轴GUID）");
        return sp;
    });

    b.reg(DevControlCmdIDs::SingleAxisAbsoluteMove, [](const gf::Json& p) {
        auto sp = std::make_unique<SingleAxisAbsoluteMove_Param>();
        ParamView v(p);
        sp->commandParam.logicAxis = v.str("LogicAxis");
        sp->commandParam.speed = v.num("Speed", 0.0);
        sp->commandParam.acceleration = v.num("Acceleration", 0.0);
        sp->commandParam.targetPosition = v.num("TargetPosition", 0.0);
        requireValue(*sp, !sp->commandParam.logicAxis.empty(),
                     "缺少参数LogicAxis（逻辑轴GUID）");
        requireValue(*sp, v.has("TargetPosition"), "缺少参数TargetPosition（目标位置）");
        return sp;
    });

    b.reg(DevControlCmdIDs::SingleAxisRelativeMove, [](const gf::Json& p) {
        auto sp = std::make_unique<SingleAxisRelativeMove_Param>();
        ParamView v(p);
        sp->commandParam.logicAxis = v.str("LogicAxis");
        sp->commandParam.speed = v.num("Speed", 0.0);
        sp->commandParam.acceleration = v.num("Acceleration", 0.0);
        sp->commandParam.distance = v.num("Distance", 0.0);
        requireValue(*sp, !sp->commandParam.logicAxis.empty(),
                     "缺少参数LogicAxis（逻辑轴GUID）");
        requireValue(*sp, v.has("Distance"), "缺少参数Distance（相对位移）");
        return sp;
    });

    b.reg(DevControlCmdIDs::SingleAxisVelocityMove, [](const gf::Json& p) {
        auto sp = std::make_unique<SingleAxisVelocityMove_Param>();
        ParamView v(p);
        sp->commandParam.logicAxis = v.str("LogicAxis");
        sp->commandParam.speed = v.num("Speed", 0.0);
        sp->commandParam.acceleration = v.num("Acceleration", 0.0);
        requireValue(*sp, !sp->commandParam.logicAxis.empty(),
                     "缺少参数LogicAxis（逻辑轴GUID）");
        requireValue(*sp, v.has("Speed"), "缺少参数Speed（运行速度）");
        return sp;
    });

    b.reg(DevControlCmdIDs::SingleAxisStop, [](const gf::Json& p) {
        auto sp = std::make_unique<SingleAxisStop_Param>();
        ParamView v(p);
        sp->commandParam.logicAxis = v.str("LogicAxis");
        // G5：StopMoveInstruction.MotionControlAxisStopType（0 立即停 / 1 减速停）
        if (v.has("MotionControlAxisStopType")) {
            sp->commandParam.motionControlAxisStopType = v.i32("MotionControlAxisStopType", 0);
        } else if (v.has("Emergency")) {
            // 兼容历史 Emergency 布尔：急停 -> 立即停(0)，否则减速停(1)
            sp->commandParam.motionControlAxisStopType = v.boolean("Emergency", false) ? 0 : 1;
        }
        requireValue(*sp, !sp->commandParam.logicAxis.empty(),
                     "缺少参数LogicAxis（逻辑轴GUID）");
        return sp;
    });

    // ------------------------------------------------------------------
    // 多轴插补（4 条）
    // ------------------------------------------------------------------
    b.reg(DevControlCmdIDs::TwoAxisLinearInterpolation, [](const gf::Json& p) {
        auto sp = std::make_unique<TwoAxisLinearInterpolation_Param>();
        ParamView v(p);
        fillInterpolation(v, sp->commandParam, *sp);
        return sp;
    });

    b.reg(DevControlCmdIDs::TwoAxisCircularInterpolation, [](const gf::Json& p) {
        auto sp = std::make_unique<TwoAxisCircularInterpolation_Param>();
        ParamView v(p);
        fillInterpolation(v, sp->commandParam, *sp);
        sp->commandParam.arcDirection = v.i32("ArcDirection", 0);
        sp->commandParam.centerPosition = numArray(v, "CenterPosition", "Center");
        return sp;
    });

    b.reg(DevControlCmdIDs::ThreeAxisLinearInterpolation, [](const gf::Json& p) {
        auto sp = std::make_unique<ThreeAxisLinearInterpolation_Param>();
        ParamView v(p);
        fillInterpolation(v, sp->commandParam, *sp);
        return sp;
    });

    b.reg(DevControlCmdIDs::ThreeAxisCircularInterpolation, [](const gf::Json& p) {
        auto sp = std::make_unique<ThreeAxisCircularInterpolation_Param>();
        ParamView v(p);
        fillInterpolation(v, sp->commandParam, *sp);
        sp->commandParam.arcDirection = v.i32("ArcDirection", 0);
        sp->commandParam.centerPosition = numArray(v, "CenterPosition", "Center");
        return sp;
    });

    // ------------------------------------------------------------------
    // 视觉（10 条）：参数只有 VisionID + 通用 CommandParam，无必填
    // ------------------------------------------------------------------
    const auto bindVision = [](const gf::Json& p) {
        ParamView v(p);
        VisionCommandParam cp;
        cp.modelName = v.str("ModelName");
        cp.param1 = v.str("Param1");
        cp.param2 = v.str("Param2");
        std::string visionId = v.str("VisionID");
        if (visionId.empty()) visionId = v.topStr("VisionGuid");  // 兼容写法
        return std::make_pair(visionId, cp);
    };

#define BIND_VISION(NAME)                                                    \
    b.reg(DevControlCmdIDs::NAME, [bindVision](const gf::Json& p) {     \
        auto sp = std::make_unique<NAME##_Param>();                          \
        auto pr = bindVision(p);                                             \
        sp->visionID = pr.first;                                             \
        sp->commandParam = pr.second;                                        \
        return sp;                                                           \
    })

    BIND_VISION(SearchMark);
    BIND_VISION(CalibrateFor9Pt);
    BIND_VISION(CalibForFlying);
    BIND_VISION(CoordinateTransform);
    BIND_VISION(CreateModel);
    BIND_VISION(ScanCode);
    BIND_VISION(SearchBlob);
    BIND_VISION(SetIOInstance);

#undef BIND_VISION

    b.reg(DevControlCmdIDs::GetFlyingRst, [bindVision](const gf::Json& p) {
        auto sp = std::make_unique<GetFlyingRst_Param>();
        sp->visionID = bindVision(p).first;
        return sp;
    });
    b.reg(DevControlCmdIDs::GrabOne, [bindVision](const gf::Json& p) {
        auto sp = std::make_unique<GrabOne_Param>();
        sp->visionID = bindVision(p).first;
        return sp;
    });

    // ------------------------------------------------------------------
    // IO（3 条）
    // ------------------------------------------------------------------
    b.reg(DevControlCmdIDs::SetIOOutput, [](const gf::Json& p) {
        auto sp = std::make_unique<SetIOOutput_Param>();
        ParamView v(p);
        sp->ioGuid = v.str("IOGuid");
        sp->level = v.boolean("Level", false);
        requireValue(*sp, !sp->ioGuid.empty(), "缺少参数IOGuid（IO点位GUID）");
        return sp;
    });
    b.reg(DevControlCmdIDs::GetIOInput, [](const gf::Json& p) {
        auto sp = std::make_unique<GetIOInput_Param>();
        ParamView v(p);
        sp->ioGuid = v.str("IOGuid");
        requireValue(*sp, !sp->ioGuid.empty(), "缺少参数IOGuid（IO点位GUID）");
        return sp;
    });
    b.reg(DevControlCmdIDs::WaitIOInput, [](const gf::Json& p) {
        auto sp = std::make_unique<WaitIOInput_Param>();
        ParamView v(p);
        sp->ioGuid = v.str("IOGuid");
        sp->level = v.boolean("Level", false);
        sp->timeoutMs = v.i32("TimeoutMs", 3000);
        sp->pollIntervalMs = v.i32("PollIntervalMs", 10);
        if (sp->pollIntervalMs <= 0) {
            sp->pollIntervalMs = 10;
        }
        requireValue(*sp, !sp->ioGuid.empty(), "缺少参数IOGuid（IO点位GUID）");
        return sp;
    });

    // ------------------------------------------------------------------
    // RFID（3 条）：RegisterCount 的取值校验留在命令实现里（属业务语义）
    // ------------------------------------------------------------------
    b.reg(DevControlCmdIDs::ConnectRFID, [](const gf::Json& p) {
        auto sp = std::make_unique<ConnectRFID_Param>();
        ParamView v(p);
        sp->deviceAddress = v.i32("DeviceAddress", 0);
        return sp;
    });
    b.reg(DevControlCmdIDs::ReadRFID, [](const gf::Json& p) {
        auto sp = std::make_unique<ReadRFID_Param>();
        ParamView v(p);
        sp->deviceAddress = v.i32("DeviceAddress", 0);
        sp->startRegisterAddress = v.i32("StartRegisterAddress", 0);
        sp->registerCount = v.i32("RegisterCount", 0);
        return sp;
    });
    b.reg(DevControlCmdIDs::WriteRFID, [](const gf::Json& p) {
        auto sp = std::make_unique<WriteRFID_Param>();
        ParamView v(p);
        sp->deviceAddress = v.i32("DeviceAddress", 0);
        sp->startRegisterAddress = v.i32("StartRegisterAddress", 0);
        sp->registerCount = v.i32("RegisterCount", 0);
        // Data 为原始字节数组（JSON 里按数字数组下发）
        const gf::Json* arr = v.arr("Data");
        if (arr) {
            for (std::size_t i = 0; i < arr->size(); ++i) {
                const gf::Json& e = arr->at(i);
                sp->data.push_back(static_cast<uint8_t>(e.isNumber() ? e.asNumber() : 0.0));
            }
        }
        return sp;
    });

    // ------------------------------------------------------------------
    // CategoryA（4 条）
    // ------------------------------------------------------------------
    const auto bindCategoryA = [](const gf::Json& p) {
        auto sp = CategoryACommandParam{};
        ParamView v(p);
        sp.axisGuids = strArray(v, "AxisGuids", "Axis");
        sp.targetPosition = numArray(v, "TargetPosition", "Pos");
        sp.speed = v.num("Speed", 0.0);
        sp.acceleration = v.num("Acceleration", 0.0);
        return sp;
    };

#define BIND_CATEGORY_A(NAME, ID)                                            \
    b.reg(ID, [bindCategoryA](const gf::Json& p) {                      \
        auto sp = std::make_unique<NAME##_Param>();                          \
        sp->commandParam = bindCategoryA(p);                                 \
        return sp;                                                           \
    })

    BIND_CATEGORY_A(ContinuousInterpolationMotion,
                    DevControlCategoryACmdIDs::ContinuousInterpolationMotion);
    BIND_CATEGORY_A(PositionComparison2D,
                    DevControlCategoryACmdIDs::PositionComparison2D);
    BIND_CATEGORY_A(ManualPositionComparison,
                    DevControlCategoryACmdIDs::ManualPositionComparison);
    BIND_CATEGORY_A(StopPositionComparison,
                    DevControlCategoryACmdIDs::StopManualPositionComparison);

#undef BIND_CATEGORY_A

    // ------------------------------------------------------------------
    // 系统配置（3 条）
    // ------------------------------------------------------------------
    b.reg(SystemConfigCmdIDs::RegisterMotionCard, [](const gf::Json& p) {
        auto sp = std::make_unique<RegisterMotionCard_Param>();
        ParamView v(p);
        sp->cardGuid = v.str("CardGuid");
        sp->cardName = v.str("CardName");
        sp->cardType = v.str("CardType");
        sp->axisCount = v.i32("AxisCount", 0);
        sp->axisGuids = strArray(v, "AxisGuids", "AxisGuid");
        sp->axisAliases = strArray(v, "AxisAliases", "AxisAlias");
        sp->axisIndexes = intArray(v, "AxisIndexes", "AxisIndex");
        requireValue(*sp, !sp->cardGuid.empty(), "缺少参数CardGuid");
        requireValue(*sp, !sp->cardType.empty(), "缺少参数CardType");
        return sp;
    });
    b.reg(SystemConfigCmdIDs::RegisterDevice, [](const gf::Json& p) {
        auto sp = std::make_unique<RegisterDevice_Param>();
        ParamView v(p);
        sp->deviceGuid = v.str("DeviceGuid");
        sp->deviceName = v.str("DeviceName");
        sp->deviceType = v.str("DeviceType");
        requireValue(*sp, !sp->deviceGuid.empty(), "缺少参数DeviceGuid");
        requireValue(*sp, !sp->deviceType.empty(), "缺少参数DeviceType");
        return sp;
    });
    b.reg(SystemConfigCmdIDs::RegisterVision, [](const gf::Json& p) {
        auto sp = std::make_unique<RegisterVision_Param>();
        ParamView v(p);
        sp->visionGuid = v.str("VisionGuid");
        sp->visionName = v.str("VisionName");
        sp->visionType = v.str("VisionType");
        requireValue(*sp, !sp->visionGuid.empty(), "缺少参数VisionGuid");
        requireValue(*sp, !sp->visionType.empty(), "缺少参数VisionType");
        return sp;
    });
    b.reg(SystemConfigCmdIDs::QueryElectricalTopology, [](const gf::Json&) {
        return std::make_unique<QueryElectricalTopology_Param>();
    });
}

}  // namespace core
}  // namespace RTOSDevControlModule
