#pragma once

#include <robot_model_interface/robot_model.hpp>

#include <string>

namespace robot_motion_hardware
{
// Add a ros2_control system to a copy of the configured world URDF.
std::string mujoco_hardware_description(const robot_model_interface::RobotModelInterface& robot);
}  // namespace robot_motion_hardware
