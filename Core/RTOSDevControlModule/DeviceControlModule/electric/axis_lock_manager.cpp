#include "DeviceControlModule/electric/axis_lock_manager.h"

#include <cstdio>

namespace RTOSDevControlModule {
namespace electric {

std::string AxisLockManager::makeKey(const std::string& cardGuid, int axisIndex) {
    char buf[24];
    std::snprintf(buf, sizeof(buf), ":%d", axisIndex);
    return cardGuid + buf;
}

}  // namespace electric
}  // namespace RTOSDevControlModule
