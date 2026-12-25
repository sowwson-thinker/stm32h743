// ============================================================================
// 设备控制业务指令 —— 视觉类（对应 G5 GKG.Robot.Basic/设备控制命令/视觉，共 10 条）
//   SearchMark / CreateModel / SearchBlob / CalibrateFor9Pt / CalibForFlying /
//   CoordinateTransform / ScanCode / GetFlyingRst / GrabOne / SetIOInstance
//
// 寻址与 G5 一致：参数携带 VisionID（视觉分析设备 GUID），经 BasicRobot 的
// getVisionDriverByParam 选择视觉驱动；这里经模块电气管理解析到视觉驱动对象。
// 本控制板通常不接相机（架构图视觉为独立工厂分支），未配置视觉设备时返回明确
// 错误，配置了仿真视觉时返回 analyze() 的占位结果，命令链路仍可完整验证。
// ============================================================================

#include <memory>
#include <string>

#include "DeviceControlModule/core/dev_control_cmd_executor.h"
#include "DeviceControlModule/core/dev_control_cmd_ids.h"
#include "DeviceControlModule/core/idev_control_cmd.h"

namespace RTOSDevControlModule {
namespace core {

namespace {

// 取视觉参数里的 VisionID；未显式给定时使用主视觉设备（第一张）。
electric::VisionDriver* pickVision(DevControlContext& ctx,
                                   const gf::ParamValueList& p,
                                   gf::ParamValueList& resp) {
    std::string visionId;
    if (p.tryGetString("VisionID", visionId) && !visionId.empty()) {
        electric::VisionDriver* v = ctx.resolveVision(visionId);
        if (!v) resp.setError("视觉设备不存在: " + visionId);
        return v;
    }
    // 未指定时取电气管理中的第一张视觉卡（对应单一相机的常见配置）
    auto all = ctx.electrical()->snapshotVisions();
    if (all.empty()) {
        resp.setError("未配置视觉分析设备(VisionID)");
        return nullptr;
    }
    return all.front();
}

// 触发一次分析并把通用结果回填（OffsetX/OffsetY/Angle）
bool runAnalyze(electric::VisionDriver* v, const gf::ParamValueList& p,
                gf::ParamValueList& resp) {
    std::string model;
    p.tryGetString("ModelName", model);
    hal::VisionResult r;
    int rc = v->iface()->analyze(model, r);
    if (rc != 0 || !r.ok) {
        resp.setError(r.message.empty() ? "视觉分析未就绪或执行失败" : r.message);
        return false;
    }
    resp.setOK();
    resp.set("OffsetX", std::to_string(r.offsetX));
    resp.set("OffsetY", std::to_string(r.offsetY));
    resp.set("Angle", std::to_string(r.angle));
    return true;
}

// 有结果产出的视觉命令
#define VISION_ANALYZE_CMD(CLASS, ID)                                             \
class CLASS : public IDevControlCmd {                                            \
public:                                                                          \
    std::string cmdId() const override { return ID; }                            \
    void execute(DevControlContext& ctx, const gf::ParamValueList& p,            \
                 gf::ParamValueList& resp) override {                            \
        electric::VisionDriver* v = pickVision(ctx, p, resp);                   \
        if (v) runAnalyze(v, p, resp);                                          \
    }                                                                            \
}

VISION_ANALYZE_CMD(CmdSearchMark, DevControlCmdIDs::SearchMark);
VISION_ANALYZE_CMD(CmdSearchBlob, DevControlCmdIDs::SearchBlob);
VISION_ANALYZE_CMD(CmdCalibrateFor9Pt, DevControlCmdIDs::CalibrateFor9Pt);
VISION_ANALYZE_CMD(CmdCalibForFlying, DevControlCmdIDs::CalibForFlying);
VISION_ANALYZE_CMD(CmdCoordinateTransform, DevControlCmdIDs::CoordinateTransform);
VISION_ANALYZE_CMD(CmdScanCode, DevControlCmdIDs::ScanCode);

#undef VISION_ANALYZE_CMD

// 仅触发拍照/建模，无补偿结果的命令：能调到驱动即视为成功
#define VISION_TRIGGER_CMD(CLASS, ID)                                             \
class CLASS : public IDevControlCmd {                                            \
public:                                                                          \
    std::string cmdId() const override { return ID; }                            \
    void execute(DevControlContext& ctx, const gf::ParamValueList& p,            \
                 gf::ParamValueList& resp) override {                            \
        electric::VisionDriver* v = pickVision(ctx, p, resp);                   \
        if (!v) return;                                                          \
        hal::VisionResult r;                                                     \
        if (v->iface()->analyze(std::string(), r) != 0) {                       \
            resp.setError("视觉设备未就绪"); return;                             \
        }                                                                         \
        resp.setOK();                                                            \
    }                                                                            \
}

VISION_TRIGGER_CMD(CmdCreateModel, DevControlCmdIDs::CreateModel);
VISION_TRIGGER_CMD(CmdGrabOne, DevControlCmdIDs::GrabOne);
VISION_TRIGGER_CMD(CmdSetIOInstance, DevControlCmdIDs::SetIOInstance);

#undef VISION_TRIGGER_CMD

// 飞行拍摄结果查询：无相机时返回未就绪
class CmdGetFlyingRst : public IDevControlCmd {
public:
    std::string cmdId() const override { return DevControlCmdIDs::GetFlyingRst; }
    void execute(DevControlContext& ctx, const gf::ParamValueList& p,
                 gf::ParamValueList& resp) override {
        electric::VisionDriver* v = pickVision(ctx, p, resp);
        if (!v) return;
        hal::VisionResult r;
        if (v->iface()->analyze(std::string(), r) != 0 || !r.ok) {
            resp.setError("暂无飞行拍摄结果"); return;
        }
        resp.setOK();
        resp.set("OffsetX", std::to_string(r.offsetX));
        resp.set("OffsetY", std::to_string(r.offsetY));
        resp.set("Angle", std::to_string(r.angle));
    }
};

template <typename T>
void regVision(DevControlCmdPluginManager& pm) {
    pm.registerCmd(T{}.cmdId(), []() -> std::unique_ptr<IDevControlCmd> {
        return std::make_unique<T>();
    });
}

}  // namespace

void registerVisionCommands(DevControlCmdPluginManager& pm) {
    regVision<CmdSearchMark>(pm);
    regVision<CmdCalibForFlying>(pm);
    regVision<CmdCalibrateFor9Pt>(pm);
    regVision<CmdCoordinateTransform>(pm);
    regVision<CmdCreateModel>(pm);
    regVision<CmdGetFlyingRst>(pm);
    regVision<CmdGrabOne>(pm);
    regVision<CmdScanCode>(pm);
    regVision<CmdSearchBlob>(pm);
    regVision<CmdSetIOInstance>(pm);
}

}  // namespace core
}  // namespace RTOSDevControlModule
