#pragma once

// ============================================================================
// 模块电气管理对象（对应架构图中部棕色八边形）
//   ModuleElectricalManager
//
// 本质是"配置中心 + 装配中心"（对应需求 5）：
//   * 持有三个工厂（运控卡/设备/视觉），并透传它们的"接口注册表"，
//     换新卡型只需先注册一次该型接口实现；
//   * 主要吃"配置"：整包 build(cfg) 或运行期增量注册
//     addCard/addDevice/addVision。设备控制指令里下发的配置信息最终就走这里，
//     收到配置 -> 经对应工厂创建驱动 -> 注册回调与可查询入口；
//   * 向命令执行对象提供按 GUID 查卡/轴/IO/视觉的统一入口；
//   * 持有"设备控制指令回调对象" DevControlCallbackHub（多设备可注册，见
//     dev_control_callback.h）。
//
// 与 C# 的对应：AxisControlPluginMng（运控卡插件）+ ImeConfigDataManager
// （电气配置）在架构图上被收敛为这一个对象。
// ============================================================================

#include <map>
#include <memory>
#include <string>
#include <vector>

#include "CommonModule/os/os_diag.h"
#include "CommonModule/os/os_mutex.h"
#include "DeviceControlModule/electric/dev_control_callback.h"
#include "DeviceControlModule/electric/driver_objects.h"
#include "DeviceControlModule/factory/driver_factories.h"

namespace RTOSDevControlModule {
namespace electric {

/// 整套电气配置：若干运控卡 + 若干设备 + 若干视觉
struct ModuleElectricalCfg {
    std::vector<AxisCardCfg> cards;
    std::vector<DeviceCfg> devices;
    std::vector<VisionCfg> visions;
};

class ModuleElectricalManager {
public:
    ModuleElectricalManager()
        : cardFactory_(std::make_unique<AxisCardDriverFactory>()),
          deviceFactory_(std::make_unique<DeviceDriverFactory>()),
          visionFactory_(std::make_unique<VisionDriverFactory>()) {}

    ModuleElectricalManager(std::unique_ptr<AxisCardDriverFactory> cardFactory,
                            std::unique_ptr<DeviceDriverFactory> deviceFactory,
                            std::unique_ptr<VisionDriverFactory> visionFactory)
        : cardFactory_(std::move(cardFactory)),
          deviceFactory_(std::move(deviceFactory)),
          visionFactory_(std::move(visionFactory)) {}

    // ---- 接口注册表透传（换新卡型 / 新设备：先注册接口实现）----
    void registerAxisInterface(const std::string& type, AxisInterfaceMaker maker) {
        cardFactory_->registerInterface(type, std::move(maker));
    }
    void registerDeviceInterface(const std::string& type, DeviceInterfaceMaker maker) {
        deviceFactory_->registerInterface(type, std::move(maker));
    }
    void registerVisionInterface(const std::string& type, VisionInterfaceMaker maker) {
        visionFactory_->registerInterface(type, std::move(maker));
    }
    // 板级平台兜底（注册表未命中时）
    void setAxisFallback(AxisInterfaceMaker fn) { cardFactory_->setFallback(std::move(fn)); }
    void setDeviceFallback(DeviceInterfaceMaker fn) { deviceFactory_->setFallback(std::move(fn)); }
    void setVisionFallback(VisionInterfaceMaker fn) { visionFactory_->setFallback(std::move(fn)); }

    /// 整包配置初始化：清空后按配置创建全部驱动。返回成功创建的运控卡数；
    /// 单张卡失败不中断整体（与 C# 一致），错误写入 errMsg。
    int build(const ModuleElectricalCfg& cfg, std::string& errMsg) {
        os::LockGuard lk(mutex_);
        cards_.clear();
        devices_.clear();
        visions_.clear();
        cardByGuid_.clear();
        deviceByGuid_.clear();
        visionByGuid_.clear();

        int okCards = 0;
        RTOSDEV_DIAG("[INIT] electrical build begin: cards=%u devices=%u visions=%u\n",
                     static_cast<unsigned>(cfg.cards.size()),
                     static_cast<unsigned>(cfg.devices.size()),
                     static_cast<unsigned>(cfg.visions.size()));
        for (const auto& cc : cfg.cards) {
            if (addCardLocked(cc, errMsg)) ++okCards;
        }
        for (const auto& dc : cfg.devices) addDeviceLocked(dc, errMsg);
        for (const auto& vc : cfg.visions) addVisionLocked(vc, errMsg);
        RTOSDEV_DIAG("[INIT] electrical build end: cards ok=%d / %u, devices=%u, visions=%u\n",
                     okCards, static_cast<unsigned>(cfg.cards.size()),
                     static_cast<unsigned>(devices_.size()),
                     static_cast<unsigned>(visions_.size()));
        return okCards;
    }

    // ---- 运行期增量装配：注册一个对象，并广播配置变更（线程安全）----
    // 注意：整包 build() 走 addXxxLocked，不广播；这里是装配期之外的增量入口。
    bool addCard(const AxisCardCfg& cc, std::string& errMsg) {
        bool ok;
        {
            os::LockGuard lk(mutex_);
            ok = addCardLocked(cc, errMsg);
        }
        if (ok) {
            callbacks_.raise(DevControlEventTopic::ConfigChanged,
                             "{\"Kind\":\"AxisCard\",\"CardGuid\":\"" + cc.cardGuid + "\"}");
        }
        return ok;
    }
    bool addDevice(const DeviceCfg& dc, std::string& errMsg) {
        bool ok;
        {
            os::LockGuard lk(mutex_);
            ok = addDeviceLocked(dc, errMsg);
        }
        if (ok) {
            callbacks_.raise(DevControlEventTopic::ConfigChanged,
                             "{\"Kind\":\"Device\",\"DeviceGuid\":\"" + dc.deviceGuid + "\"}");
        }
        return ok;
    }
    bool addVision(const VisionCfg& vc, std::string& errMsg) {
        bool ok;
        {
            os::LockGuard lk(mutex_);
            ok = addVisionLocked(vc, errMsg);
        }
        if (ok) {
            callbacks_.raise(DevControlEventTopic::ConfigChanged,
                             "{\"Kind\":\"Vision\",\"VisionGuid\":\"" + vc.visionGuid + "\"}");
        }
        return ok;
    }

    // ---- 运控卡 / 轴查询 ----
    AxisCardDriver* tryGetCard(const std::string& cardGuid) const {
        os::LockGuard lk(mutex_);
        auto it = cardByGuid_.find(cardGuid);
        return it == cardByGuid_.end() ? nullptr : it->second.get();
    }
    std::size_t cardCount() const {
        os::LockGuard lk(mutex_);
        return cards_.size();
    }
    /// 快照式取卡 GUID 列表（供执行器重建逻辑轴绑定表）
    std::vector<AxisCardDriver*> snapshotCards() const {
        os::LockGuard lk(mutex_);
        std::vector<AxisCardDriver*> out;
        out.reserve(cards_.size());
        for (const auto& c : cards_) out.push_back(c.get());
        return out;
    }

    /// 在指定卡上按轴 GUID/别名解析物理轴号
    bool tryGetAxisIndex(const std::string& cardGuid,
                         const std::string& axisGuid, int& axisIndex) const {
        AxisCardDriver* card = tryGetCard(cardGuid);
        return card && card->resolveAxis(axisGuid, axisIndex);
    }

    /// 不指定卡时跨卡查找轴，命中时回填卡 GUID
    bool tryGetLogicalAxis(const std::string& axisGuid,
                           std::string& cardGuid, int& axisIndex) const {
        auto cards = snapshotCards();
        for (AxisCardDriver* card : cards) {
            int idx = 0;
            if (card->resolveAxis(axisGuid, idx)) {
                cardGuid = card->guid();
                axisIndex = idx;
                return true;
            }
        }
        return false;
    }

    // ---- 设备 / IO 查询 ----
    DeviceDriver* tryGetDevice(const std::string& deviceGuid) const {
        os::LockGuard lk(mutex_);
        auto it = deviceByGuid_.find(deviceGuid);
        return it == deviceByGuid_.end() ? nullptr : it->second.get();
    }

    /// 跨设备按 IO GUID 查找通道，命中时回填设备 GUID
    bool tryGetIoChannel(const std::string& ioGuid,
                         std::string& deviceGuid, hal::IoChannelInfo& ch) const {
        os::LockGuard lk(mutex_);
        for (const auto& dev : devices_) {
            if (dev->resolveIo(ioGuid, ch)) {
                deviceGuid = dev->guid();
                return true;
            }
        }
        return false;
    }
    std::size_t deviceCount() const {
        os::LockGuard lk(mutex_);
        return devices_.size();
    }

    // ---- 视觉查询 ----
    VisionDriver* tryGetVision(const std::string& visionGuid) const {
        os::LockGuard lk(mutex_);
        auto it = visionByGuid_.find(visionGuid);
        return it == visionByGuid_.end() ? nullptr : it->second.get();
    }
    std::size_t visionCount() const {
        os::LockGuard lk(mutex_);
        return visions_.size();
    }
    /// 快照式取视觉指针列表
    std::vector<VisionDriver*> snapshotVisions() const {
        os::LockGuard lk(mutex_);
        std::vector<VisionDriver*> out;
        out.reserve(visions_.size());
        for (const auto& v : visions_) out.push_back(v.get());
        return out;
    }

    // ---- 设备控制指令回调对象（多设备可注册）----
    DevControlCallbackHub& callbacks() { return callbacks_; }
    const DevControlCallbackHub& callbacks() const { return callbacks_; }
    // 兼容旧的单回调写法：转发到回调对象（订阅全部主题）。
    int setCallback(IDevControlCallback* cb) { return callbacks_.attach(cb); }

private:
    bool addCardLocked(const AxisCardCfg& cc, std::string& errMsg) {
        auto drv = cardFactory_->create(cc);
        if (!drv) {
            errMsg = "运控卡初始化失败，运控卡类型ID：" + cc.cardType +
                     "，运控卡名称:" + cc.cardName;
            RTOSDEV_DIAG("[INIT]   card FAIL: type=%s name=%s err=%s\n",
                         cc.cardType.c_str(), cc.cardName.c_str(), errMsg.c_str());
            return false;
        }
        cardByGuid_[drv->guid()] = drv;
        cards_.push_back(drv);
        RTOSDEV_DIAG("[INIT]   card OK: guid=%s type=%s name=%s axes=%u\n",
                     drv->guid().c_str(), cc.cardType.c_str(), drv->name().c_str(),
                     static_cast<unsigned>(drv->axes().size()));
        return true;
    }
    bool addDeviceLocked(const DeviceCfg& dc, std::string& errMsg) {
        auto drv = deviceFactory_->create(dc);
        if (!drv) {
            errMsg = "设备初始化失败，设备类型ID：" + dc.deviceType +
                     "，设备名称:" + dc.deviceName;
            RTOSDEV_DIAG("[INIT]   device FAIL: type=%s name=%s err=%s\n",
                         dc.deviceType.c_str(), dc.deviceName.c_str(), errMsg.c_str());
            return false;
        }
        deviceByGuid_[drv->guid()] = drv;
        devices_.push_back(drv);
        RTOSDEV_DIAG("[INIT]   device OK: guid=%s type=%s name=%s\n",
                     drv->guid().c_str(), dc.deviceType.c_str(), drv->name().c_str());
        return true;
    }
    bool addVisionLocked(const VisionCfg& vc, std::string& errMsg) {
        auto drv = visionFactory_->create(vc);
        if (!drv) {
            errMsg = "视觉设备初始化失败，视觉类型ID：" + vc.visionType +
                     "，视觉名称:" + vc.visionName;
            RTOSDEV_DIAG("[INIT]   vision FAIL: type=%s name=%s err=%s\n",
                         vc.visionType.c_str(), vc.visionName.c_str(), errMsg.c_str());
            return false;
        }
        visionByGuid_[drv->guid()] = drv;
        visions_.push_back(drv);
        RTOSDEV_DIAG("[INIT]   vision OK: guid=%s type=%s name=%s\n",
                     drv->guid().c_str(), vc.visionType.c_str(), drv->name().c_str());
        return true;
    }

    std::unique_ptr<AxisCardDriverFactory> cardFactory_;
    std::unique_ptr<DeviceDriverFactory> deviceFactory_;
    std::unique_ptr<VisionDriverFactory> visionFactory_;

    std::vector<std::shared_ptr<AxisCardDriver>> cards_;
    std::vector<std::shared_ptr<DeviceDriver>> devices_;
    std::vector<std::shared_ptr<VisionDriver>> visions_;

    std::map<std::string, std::shared_ptr<AxisCardDriver>> cardByGuid_;
    std::map<std::string, std::shared_ptr<DeviceDriver>> deviceByGuid_;
    std::map<std::string, std::shared_ptr<VisionDriver>> visionByGuid_;

    DevControlCallbackHub callbacks_;
    mutable os::Mutex mutex_;
};

}  // namespace electric
}  // namespace RTOSDevControlModule
