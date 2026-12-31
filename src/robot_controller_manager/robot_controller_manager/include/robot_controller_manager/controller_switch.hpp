#pragma once

#include <robot_common/controller_switcher.hpp>

namespace robot_controller_manager
{
// Keep the original public names for clients of the controller manager.
using robot_common::ControllerSwitchRequest;
using robot_common::ControllerSwitchResult;
using robot_common::ControllerSwitchStatus;
}  // namespace robot_controller_manager
