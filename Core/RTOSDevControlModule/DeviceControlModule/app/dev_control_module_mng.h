#pragma once

// ============================================================================
// 设备控制模块管理对象 —— 对应 C# VirtualRTOSDevControlModuleMng
//   DevControlModuleMng
//
// 负责装配：
//   HardwarePlatform（平台硬件）
//      -> 三个驱动工厂（运控卡/设备/视觉）
//          -> ModuleElectricalManager（按电气配置创建全部驱动）
//              -> DevControlCmdExecutor（命令执行对象，内含插件管理器 + 29 条 G5 业务指令）
// 启动后向通讯对象暴露唯一的 dispatch() 入口：命令ID + JSON参数 -> JSON结果。
// ============================================================================

#include <memory>
#include <string>

#include "DeviceControlModule/core/dev_control_cmd_executor.h"
#include "DeviceControlModule/electric/module_electrical_manager.h"
#include "DeviceControlModule/factory/driver_factories.h"
#include "MotionCardModule/interface/hardware_platform.h"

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
    // 扩展方式：换新卡型时，可在 init 前经 electrical()->registerMotionInterface
    // 直接向工厂注册新型号接口实现；也可仅在 platform 注册类型构造器。运行期还可
    // 通过系统配置指令 RegisterMotionCard/RegisterDevice/RegisterVision 下发配置
    // 增量注册，无需改动命令层。
    bool init(std::string& errMsg) {
        using namespace electric;
        ensureElectrical();  // 复用 init 前可能已注册的接口实现

        // 平台兜底：工厂接口注册表未命中时，向板级硬件平台要接口实现。
        electrical_->setMotionFallback(
            [this](const MotionCardCfg& c) -> hal::IMotionCardInterface* {
                return platform_->spawnMotion(c.cardType, c.cardGuid).release();
            });
        electrical_->setDeviceFallback(
            [this](const DeviceCfg& c) -> hal::IDeviceInterface* {
                return platform_->spawnDevice(c.deviceType, c.deviceGuid).release();
            });
        electrical_->setVisionFallback(
            [this](const VisionCfg& c) -> hal::IVisionInterface* {
                return platform_->spawnVision(c.visionType, c.visionGuid).release();
            });

        int cards = electrical_->build(electricalCfg_, errMsg);
        if (cards <= 0) {
            return false;
        }

        executor_ = std::make_unique<core::DevControlCmdExecutor>(cfg_, electrical_);
        return true;
    }

    /// 命令派发入口（供通讯对象调用）：命令ID + JSON 参数 -> JSON 结果字符串。
    /// 入参 json 为上位机参数对象（已去掉功能标识外壳），返回 JsResult 内层 JSON。
    ///
    /// G5 业务指令在 C# 里是强类型嵌套结构（CommandParam 内层、插补轴数组），
    /// 这里把它们展平为命令统一使用的键值表，键名与 G5 属性逐字一致：
    ///   * 单轴：Param.CommandParam.{LogicAxis,Speed,Acceleration,TargetPosition,...}
    ///   * 插补：Param.{AxisGuids[],TargetPosition[],Speed,Acceleration}
    ///   * IO/RFID/视觉：参数即在 Param 顶层。
    std::string dispatch(const std::string& cmdId, const gf::Json& paramJson) {
        gf::Json flat;
        flattenBusinessParam(paramJson, flat);
        gf::ParamValueList req(flat);
        gf::ParamValueList resp;
        executor_->execDevControlCmd(cmdId, req, resp);
        return resp.toJsonString();
    }

    // 把强类型业务参数展平成单一对象（命令层只读这一层）。
    static void flattenBusinessParam(const gf::Json& in, gf::Json& out) {
        if (!in.isObject()) { out = in; return; }

        // 1) 顶层标量直接拷贝
        for (const auto& kv : in.members()) {
            const gf::Json& v = kv.second;
            if (v.isObject()) continue;          // CommandParam 等内层对象稍后提升
            if (v.isArray()) continue;           // 数组按语义展开
            out.set(kv.first, v);
        }

        // 2) CommandParam / 其它单层内层对象：提升其标量成员到顶层
        for (const auto& kv : in.members()) {
            const gf::Json& v = kv.second;
            if (v.isObject()) {
                for (const auto& inner : v.members()) {
                    if (!inner.second.isArray()) out.set(inner.first, inner.second);
                }
            }
        }

        // 3) 多轴插补：AxisGuids[i] -> Axis{i}，TargetPosition[i] -> Pos{i}
        const gf::Json* guids = in.find("AxisGuids");
        if (guids && guids->isArray()) {
            for (std::size_t i = 0; i < guids->size(); ++i)
                out.set("Axis" + std::to_string(i), guids->at(i));
        }
        const gf::Json* positions = in.find("TargetPosition");
        if (positions && positions->isArray()) {
            for (std::size_t i = 0; i < positions->size(); ++i)
                out.set("Pos" + std::to_string(i), positions->at(i));
        }
        // 单轴/相对移动若把目标位置也放进数组（兼容写法）同样取第 0 个
        if (!positions || !positions->isArray() || positions->size() == 0) {
            // no-op
        }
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
    void registerMotionInterface(const std::string& type,
                                 electric::MotionInterfaceMaker maker) {
        ensureElectrical();
        electrical_->registerMotionInterface(type, std::move(maker));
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
