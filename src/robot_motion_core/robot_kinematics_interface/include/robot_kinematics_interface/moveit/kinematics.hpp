#pragma once

#include <robot_kinematics_interface/kinematics.hpp>
#include <memory>

namespace robot_model_interface { class MoveItRobotModel; }

namespace robot_kinematics_interface
{
// The evaluator retains shared ownership of the source model and its URDF.
std::unique_ptr<KinematicsInterface> make_moveit_kinematics(
    const robot_model_interface::MoveItRobotModel& model, KinematicsSelection selection = {});
}  // namespace robot_kinematics_interface
