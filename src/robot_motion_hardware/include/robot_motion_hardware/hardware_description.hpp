#pragma once

#include <robot_config/robot_config.hpp>
#include <robot_model_interface/robot_model.hpp>

#include <string>

namespace robot_motion_hardware
{
// Add a ros2_control system to a copy of the configured world URDF.
std::string generate_hardware_description(const robot_model_interface::RobotModelInterface& robot,
                                          const robot_config::HardwareConfig& config);
}  // namespace robot_motion_hardware
