#pragma once

// ============================================================================
// 设备控制业务指令接口 —— 对齐 G5 设备控制层：
//   通用设备控制指令接口 IDevControlCmd
//   指令参数基类 DevControlCmd_Param_Base / 响应基类 DevControlCmd_Response_Base
//   轴控制指令基类 AxisControlCmdBase（轴锁定 + 逻辑轴绑定表）
//
// 嵌入式适配：
//   * 强类型参数/响应在 C# 里是反射序列化对象；这里以 gf::ParamValueList
//     （键值表，线上仍是 JSON）承载，语义、键名与 G5 指令结构一致；
//   * 指令对象 execute() 内经 DevControlContext 完成"逻辑轴 GUID -> 物理轴"
//     换算、轴锁定、卡驱动共同落点调用，以及 IO/视觉访问；
//   * 结果统一写 Result("0" 成功)/data/errorMsg，与协议外壳一致。
// ============================================================================

#include <string>

#include "DeviceControlModule/electric/module_electrical_manager.h"
#include "CommonModule/param/param_list.h"

namespace RTOSDevControlModule {
namespace core {

class DevControlContext;

/// 设备控制业务指令统一接口（对应 IDevControlCmd）
class IDevControlCmd {
public:
    virtual ~IDevControlCmd() = default;

    /// 指令 ID（DevControlCmdIDs / DevControlCategoryACmdIDs 常量）
    virtual std::string cmdId() const = 0;

    /// 是否需要碰撞检测轨迹（对应 IDevControlCmd.NeedCheckCollision）
    virtual bool needCheckCollision() const { return false; }

    /// 执行分级标记：true 表示本指令会等待硬件到位（长耗时、可阻塞线程），
    /// 命令派发层据此把它从"协议栈回调线程"移到"独立命令任务"执行，避免
    /// 独占 LwIP 协议栈线程。快命令（IO 读写、状态查询、停轴/急停）保持 false。
    virtual bool blocking() const { return false; }

    /// 所需运控卡类别（base / A），默认基础类别
    virtual const char* motionCategory() const { return "base"; }

    /// 执行指令。param 为上位机参数，resp 回填 Result/data/errorMsg。
    virtual void execute(DevControlContext& ctx,
                         const gf::ParamValueList& param,
                         gf::ParamValueList& resp) = 0;
};

}  // namespace core
}  // namespace RTOSDevControlModule
