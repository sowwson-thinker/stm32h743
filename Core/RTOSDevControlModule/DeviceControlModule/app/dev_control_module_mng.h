#pragma once

// ============================================================================
// 设备控制模块管理对象 —— 对应 C# VirtualRTOSDevControlModuleMng
//   DevControlModuleMng
//
// 负责装配：
//   HardwarePlatform（平台硬件）
//      -> 三个驱动工厂（运控卡/设备/视觉）
//          -> ModuleElectricalManager（按电气配置创建全部驱动）
//              -> DevControlCmdExecutor（命令执行对象，内含插件管理器 + 参数绑定器）
// 启动后向通讯对象暴露唯一的 dispatch() 入口。
//
// 通讯边界约定（本轮改造核心）：
//   TCP 报文外壳仍是 JSON（Func / CmdID / Param -> Success / ErrCode / JsResult），
//   dispatch() 收到 Param 后【立即】交给执行器的 DevControlParamBinder 绑定成
//   G5 强类型 *_Param 对象；往下命令链（插件 -> 指令 -> 卡驱动共同落点）只在
//   强类型字段上读写，不再出现 JSON 键值表。回包时把强类型响应序列化成
//   JsResult 内层 JSON，也只在 dispatch() 这一处发生。
// ============================================================================

#include <memory>
#include <string>

#include "CommonModule/os/os_diag.h"
#include "DeviceControlModule/core/dev_control_cmd_executor.h"
#include "DeviceControlModule/electric/module_electrical_manager.h"
#include "DeviceControlModule/factory/driver_factories.h"
#include "DeviceControlModule/param/dev_control_cmd_response.h"
#include "AxisCardModule/interface/hardware_platform.h"

namespace RTOSDevControlModule {
namespace app {

class DevControlModuleMng {
public:
    DevControlModuleMng(core::DevControlModuleCfg cfg,
                        std::shared_ptr<hal::HardwarePlatform> platform,
                        electric::ModuleElectricalCfg electricalCfg)
        : cfg_(std::move(cfg)),
          platform_(std::move(platform)),
          electricalCfg_(std::move(electricalCfg)) {}

    // 初始化：建三个工厂（内建接口注册表）、装配平台兜底、建电气管理、
    // 按配置构建驱动、建执行器。
    // 返回 true 至少成功创建一张运控卡；失败信息写入 errMsg。
    //
    // 扩展方式：换新卡型时，可在 init 前经 electrical()->registerAxisInterface
    // 直接向工厂注册新型号接口实现；也可仅在 platform 注册类型构造器。运行期还可
    // 通过系统配置指令 RegisterAxisCard/RegisterDevice/RegisterVision 下发配置
    // 增量注册，无需改动命令层。
    bool init(std::string& errMsg) {
        using namespace electric;
        ensureElectrical();  // 复用 init 前可能已注册的接口实现

        RTOSDEV_DIAG("[INIT] module init begin: platform=%s\n",
                     platform_ ? "ok" : "NULL");
        RTOSDEV_DIAG("[INIT] wiring cfg: cards=%u devices=%u visions=%u\n",
                     static_cast<unsigned>(electricalCfg_.cards.size()),
                     static_cast<unsigned>(electricalCfg_.devices.size()),
                     static_cast<unsigned>(electricalCfg_.visions.size()));

        // 平台兜底：工厂接口注册表未命中时，向板级硬件平台要接口实现。
        electrical_->setAxisFallback(
            [this](const AxisCardCfg& c) -> hal::IAxisControl* {
                return platform_->spawnAxis(c.cardType, c.cardGuid).release();
            });
        electrical_->setDeviceFallback(
            [this](const DeviceCfg& c) -> hal::IAnalogStateIOBase* {
                return platform_->spawnDevice(c.deviceType, c.deviceGuid).release();
            });
        electrical_->setVisionFallback(
            [this](const VisionCfg& c) -> hal::IVisionDriver* {
                return platform_->spawnVision(c.visionType, c.visionGuid).release();
            });
        RTOSDEV_DIAG("[INIT] platform fallback wired (axis/device/vision)\n");

        int cards = electrical_->build(electricalCfg_, errMsg);
        RTOSDEV_DIAG("[INIT] electrical build: ok cards=%d want=%u\n",
                     cards, static_cast<unsigned>(electricalCfg_.cards.size()));
        if (cards <= 0) {
            RTOSDEV_DIAG("[INIT] module init FAILED: no axis card created, err=%s\n",
                         errMsg.c_str());
            return false;
        }

        executor_ = std::make_unique<core::DevControlCmdExecutor>(cfg_, electrical_);
        RTOSDEV_DIAG("[INIT] module ready: cards=%u devices=%u visions=%u\n",
                     static_cast<unsigned>(electrical_->cardCount()),
                     static_cast<unsigned>(electrical_->deviceCount()),
                     static_cast<unsigned>(electrical_->visionCount()));
        RTOSDEV_DIAG("[INIT] module init OK\n");
        return true;
    }

    /// 命令派发入口（供通讯对象调用）：命令ID + JSON 参数 -> JsResult 内层 JSON。
    /// 这是设备控制模块的通讯边界，本函数内完成两次形态转换：
    ///   * 进：报文参数 JSON -> G5 强类型 *_Param（DevControlParamBinder）
    ///   * 出：G5 强类型 *_Response -> JsResult 内层 JSON
    /// 中间的命令链只在强类型字段上走，不再携带 JSON。
    std::string dispatch(const std::string& cmdId, const gf::Json& paramJson) {
        if (!executor_) {
            return errorResult("设备控制模块尚未初始化");
        }

        std::unique_ptr<core::DevControlCmdParamBase> param =
            executor_->bindParam(cmdId, paramJson);
        if (!param) {
            // 命令未注册绑定器：上位机参数结构与本模块解析表对不上。
            return errorResult("未知的设备控制指令参数结构: " + cmdId);
        }

        std::unique_ptr<core::DevControlCmdResponseBase> resp =
            executor_->execDevControlCmd(cmdId, *param);
        if (!resp) {
            return errorResult("设备控制指令执行无结果: " + cmdId);
        }
        return resp->toJsResultString();
    }

    core::DevControlCmdExecutor* executor() { return executor_.get(); }
    electric::ModuleElectricalManager* electrical() { return electrical_.get(); }
    const core::DevControlModuleCfg& config() const { return cfg_; }

    /// 命令执行分级查询：该命令是否阻塞（会等待硬件到位）。
    /// 通讯/传输层据此把阻塞型运动命令交给独立命令任务，不独占协议栈线程；
    /// 快命令（IO、状态查询、停轴/急停）保持就地执行。
    bool isBlockingCmd(const std::string& cmdId) {
        return executor_ && executor_->isBlockingCmd(cmdId);
    }

    // ---- 可扩展入口（任意设备/模块调用）----
    /// 注册一种运控卡型号的接口实现（换新卡时只注册这一次 + 下发配置）。
    void registerAxisInterface(const std::string& type,
                                 electric::AxisInterfaceMaker maker) {
        ensureElectrical();
        electrical_->registerAxisInterface(type, std::move(maker));
    }
    void registerDeviceInterface(const std::string& type,
                                 electric::DeviceInterfaceMaker maker) {
        ensureElectrical();
        electrical_->registerDeviceInterface(type, std::move(maker));
    }
    void registerVisionInterface(const std::string& type,
                                 electric::VisionInterfaceMaker maker) {
        ensureElectrical();
        electrical_->registerVisionInterface(type, std::move(maker));
    }
    /// 挂接设备控制指令回调（多设备可多次注册，返回订阅句柄）。
    int attachCallback(electric::IDevControlCallback* cb,
                       const std::string& topicFilter = std::string()) {
        ensureElectrical();
        return electrical_->callbacks().attach(cb, topicFilter);
    }
    void detachCallback(int handle) {
        if (electrical_) electrical_->callbacks().detach(handle);
    }

private:
    /// 统一的失败回包：用强类型响应对象承载 Result/errorMsg，只在出口序列化一次。
    static std::string errorResult(const std::string& msg) {
        core::DevControlCmdResponseBase resp;
        resp.setError(msg);
        return resp.toJsResultString();
    }

    void ensureElectrical() {
        if (!electrical_) electrical_ = std::make_shared<electric::ModuleElectricalManager>();
    }
    core::DevControlModuleCfg cfg_;
    std::shared_ptr<hal::HardwarePlatform> platform_;
    electric::ModuleElectricalCfg electricalCfg_;
    std::shared_ptr<electric::ModuleElectricalManager> electrical_;
    std::unique_ptr<core::DevControlCmdExecutor> executor_;
};

}  // namespace app
}  // namespace RTOSDevControlModule
