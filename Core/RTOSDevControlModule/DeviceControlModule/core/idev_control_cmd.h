#pragma once

// ============================================================================
// 设备控制业务指令接口 —— 对齐 G5 设备控制层：
//   通用设备控制指令接口 IDevControlCmd
//   指令参数基类 DevControlCmd_Param_Base / 响应基类 DevControlCmd_Response_Base
//   轴控制指令基类 AxisControlCmdBase（轴锁定 + 逻辑轴绑定表）
//
// 嵌入式适配（本轮改造重点）：
//   * C# 里参数/响应是反射反序列化的强类型对象；C++ 无反射，改为"报文在通讯
//     边界由 DevControlParamBinder 显式绑定成 DevControlCmdParamBase 派生对象"，
//     之后整条命令链只在强类型字段上读写，不再传 JSON、不再传键值字符串表。
//   * 指令对象 execute() 内经 DevControlContext 完成"逻辑轴 GUID -> 物理轴"
//     换算、轴锁定、卡驱动共同落点调用，以及 IO/视觉访问；
//   * 执行结果由指令自己构造对应的 *_Response 强类型对象返回；
//     只有网络层回包那一刻才把响应序列化成 JsResult 内层 JSON。
// ============================================================================

#include <memory>
#include <string>

#include "DeviceControlModule/param/dev_control_cmd_param.h"
#include "DeviceControlModule/param/dev_control_cmd_response.h"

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

    /// 执行指令，返回本指令对应的强类型响应对象。
    /// param 已由 DevControlParamBinder 在通讯边界绑定为本指令的 *_Param 类型，
    /// 指令内可用 static_cast<const Xxx_Param&>(param) 直接取用（配对关系由
    /// 绑定表与命令表同处注册保证，不依赖 RTTI）。
    /// 返回 nullptr 表示执行环境缺失（执行层会补一个失败响应）。
    virtual std::unique_ptr<DevControlCmdResponseBase> execute(
        DevControlContext& ctx,
        const DevControlCmdParamBase& param) = 0;
};

}  // namespace core
}  // namespace RTOSDevControlModule
