// ============================================================================
// 设备控制业务指令 —— 视觉类（对应 G5 GKG.Robot.Basic/设备控制命令/视觉，共 10 条）
//   SearchMark / CreateModel / SearchBlob / CalibrateFor9Pt / CalibForFlying /
//   CoordinateTransform / ScanCode / GetFlyingRst / GrabOne / SetIOInstance
//
// 寻址与 G5 一致：参数携带 VisionID（视觉分析设备 GUID），经模块电气管理解析到
// 视觉驱动对象；本控制板通常不接相机，未配置视觉设备时返回明确错误，
// 配置了仿真视觉时返回占位结果，命令链路仍可完整验证。
//
// 与卡驱动一致，视觉动作也全部收敛到命令总线式：
//   业务参数 -> hal::VisionCommandParam（G5 强类型）-> IVisionDriver::execCmd，
// 真机（Stm32VisionDriver）与主机仿真（VirtualVisionDriver）两条实现路径同构。
// ============================================================================

#include <memory>
#include <string>

#include "DeviceControlModule/core/dev_control_cmd_executor.h"
#include "DeviceControlModule/core/dev_control_cmd_ids.h"
#include "DeviceControlModule/core/idev_control_cmd.h"
#include "AxisCardModule/interface/axis_card_cmd.h"

namespace RTOSDevControlModule {
namespace core {

namespace {

// 取视觉参数里的 VisionID；未显式给定时使用主视觉设备（第一张）。
electric::VisionDriver* pickVision(DevControlContext& ctx,
                                   const std::string& visionId,
                                   DevControlCmdResponseBase& resp) {
    if (!visionId.empty()) {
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

// 视觉命令统一落点：业务参数 -> hal::VisionCommandParam -> IVisionDriver::execCmd。
// 失败时把驱动返回的说明写进响应；成功返回驱动响应对象（调用方可取补偿字段）。
std::unique_ptr<hal::Vision_Cmd_Response_Base> runVisionCmd(
    electric::VisionDriver* v,
    const std::string& cmdId,
    const std::string& model,
    const std::string& visionId,
    DevControlCmdResponseBase& resp) {
    hal::VisionCommandParam vp;
    vp.visionID  = visionId;
    vp.cmdId     = cmdId;
    vp.modelName = model;

    auto rr = v->iface()->execCmd(cmdId, vp);
    if (!rr || rr->result != 0 || !rr->ok) {
        std::string msg = "视觉设备未就绪或执行失败";
        if (rr) {
            if (!rr->errorMsg.empty())      msg = rr->errorMsg;
            else if (!rr->message.empty())  msg = rr->message;
        }
        resp.setError(msg);
    }
    return rr;
}

// 有补偿结果产出的视觉命令（OffsetX/OffsetY/Angle 回填到对应响应类）
#define VISION_RESULT_CMD(CLASS, PARAMCLASS, ID, RESPCLASS)                      \
class CLASS : public IDevControlCmd {                                            \
public:                                                                          \
    std::string cmdId() const override { return ID; }                            \
    std::unique_ptr<DevControlCmdResponseBase> execute(                          \
        DevControlContext& ctx, const DevControlCmdParamBase& param) override {  \
        const auto& p = static_cast<const PARAMCLASS&>(param);                   \
        auto resp = std::make_unique<RESPCLASS>();                               \
        electric::VisionDriver* v = pickVision(ctx, p.visionID, *resp);          \
        if (!v) return resp;                                                     \
        auto rr = runVisionCmd(v, ID, p.commandParam.modelName,                  \
                               p.visionID, *resp);                               \
        if (!rr || rr->result != 0 || !rr->ok) return resp;                      \
        resp->offsetX = rr->offsetX;                                             \
        resp->offsetY = rr->offsetY;                                             \
        resp->angle = rr->angle;                                                 \
        resp->setOK();                                                           \
        return resp;                                                             \
    }                                                                            \
}

VISION_RESULT_CMD(CmdSearchMark, SearchMark_Param,
                  DevControlCmdIDs::SearchMark, SearchMark_Response);

#undef VISION_RESULT_CMD

// 只要求执行成功的视觉命令（响应类本身无补偿字段）
#define VISION_OK_CMD(CLASS, PARAMCLASS, ID, RESPCLASS)                          \
class CLASS : public IDevControlCmd {                                            \
public:                                                                          \
    std::string cmdId() const override { return ID; }                            \
    std::unique_ptr<DevControlCmdResponseBase> execute(                          \
        DevControlContext& ctx, const DevControlCmdParamBase& param) override {  \
        const auto& p = static_cast<const PARAMCLASS&>(param);                   \
        auto resp = std::make_unique<RESPCLASS>();                               \
        electric::VisionDriver* v = pickVision(ctx, p.visionID, *resp);          \
        if (!v) return resp;                                                     \
        auto rr = runVisionCmd(v, ID, p.commandParam.modelName,                  \
                               p.visionID, *resp);                               \
        if (!rr || rr->result != 0 || !rr->ok) return resp;                      \
        resp->setOK();                                                           \
        return resp;                                                             \
    }                                                                            \
}

VISION_OK_CMD(CmdSearchBlob, SearchBlob_Param,
              DevControlCmdIDs::SearchBlob, SearchBlob_Response);
VISION_OK_CMD(CmdCalibrateFor9Pt, CalibrateFor9Pt_Param,
              DevControlCmdIDs::CalibrateFor9Pt, CalibrateFor9Pt_Response);
VISION_OK_CMD(CmdCalibForFlying, CalibForFlying_Param,
              DevControlCmdIDs::CalibForFlying, CalibForFlying_Response);
VISION_OK_CMD(CmdCoordinateTransform, CoordinateTransform_Param,
              DevControlCmdIDs::CoordinateTransform, CoordinateTransform_Response);
VISION_OK_CMD(CmdScanCode, ScanCode_Param,
              DevControlCmdIDs::ScanCode, ScanCode_Response);

#undef VISION_OK_CMD

// 仅触发拍照/建模，无补偿结果的命令：能调到驱动即视为成功
#define VISION_TRIGGER_CMD(CLASS, PARAMCLASS, ID, RESPCLASS)                     \
class CLASS : public IDevControlCmd {                                            \
public:                                                                          \
    std::string cmdId() const override { return ID; }                            \
    std::unique_ptr<DevControlCmdResponseBase> execute(                          \
        DevControlContext& ctx, const DevControlCmdParamBase& param) override {  \
        const auto& p = static_cast<const PARAMCLASS&>(param);                   \
        auto resp = std::make_unique<RESPCLASS>();                               \
        electric::VisionDriver* v = pickVision(ctx, p.visionID, *resp);          \
        if (!v) return resp;                                                     \
        auto rr = runVisionCmd(v, ID, p.commandParam.modelName,                  \
                               p.visionID, *resp);                               \
        if (!rr || rr->result != 0 || !rr->ok) return resp;                      \
        resp->setOK();                                                           \
        return resp;                                                             \
    }                                                                            \
}

VISION_TRIGGER_CMD(CmdCreateModel, CreateModel_Param,
                   DevControlCmdIDs::CreateModel, CreateModel_Response);
VISION_TRIGGER_CMD(CmdSetIOInstance, SetIOInstance_Param,
                   DevControlCmdIDs::SetIOInstance, SetIOInstance_Response);

#undef VISION_TRIGGER_CMD

// GrabOne 参数类无 CommandParam，单独实现（触发抓取一次）
class CmdGrabOne : public IDevControlCmd {
public:
    std::string cmdId() const override { return DevControlCmdIDs::GrabOne; }

    std::unique_ptr<DevControlCmdResponseBase> execute(
        DevControlContext& ctx, const DevControlCmdParamBase& param) override {
        const auto& p = static_cast<const GrabOne_Param&>(param);
        auto resp = std::make_unique<GrabOne_Response>();

        electric::VisionDriver* v = pickVision(ctx, p.visionID, *resp);
        if (!v) return resp;

        auto rr = runVisionCmd(v, hal::VisionCmdIds::GrabOne, std::string(),
                               p.visionID, *resp);
        if (!rr || rr->result != 0 || !rr->ok) return resp;
        resp->setOK();
        return resp;
    }
};

// 飞行拍摄结果查询：无相机时返回未就绪
class CmdGetFlyingRst : public IDevControlCmd {
public:
    std::string cmdId() const override { return DevControlCmdIDs::GetFlyingRst; }

    std::unique_ptr<DevControlCmdResponseBase> execute(
        DevControlContext& ctx, const DevControlCmdParamBase& param) override {
        const auto& p = static_cast<const GetFlyingRst_Param&>(param);
        auto resp = std::make_unique<GetFlyingRst_Response>();

        electric::VisionDriver* v = pickVision(ctx, p.visionID, *resp);
        if (!v) return resp;

        auto rr = runVisionCmd(v, hal::VisionCmdIds::GetFlyingRst, std::string(),
                               p.visionID, *resp);
        if (!rr || rr->result != 0 || !rr->ok) return resp;
        resp->offsetX = rr->offsetX;
        resp->offsetY = rr->offsetY;
        resp->angle = rr->angle;
        resp->setOK();
        return resp;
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
