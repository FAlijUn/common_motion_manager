#pragma once

#include <robot_model_interface/robot_model.hpp>
#include <moveit/robot_model/robot_model.h>

namespace robot_model_interface
{
class MoveItRobotModel final : public RobotModelInterface
{
public:
  explicit MoveItRobotModel(const robot_config::RobotConfig& config);
  std::size_t joint_dof() const override
  {
    // A floating root stores seven position variables (translation and quaternion).
    return model_->getVariableCount() - model_->getRootJoint()->getVariableCount();
  }
  const moveit::core::RobotModel& native_model() const { return *model_; }
  moveit::core::RobotModelConstPtr native_model_ptr() const { return model_; }

private:
  moveit::core::RobotModelPtr model_;
};
}  // namespace robot_model_interface
