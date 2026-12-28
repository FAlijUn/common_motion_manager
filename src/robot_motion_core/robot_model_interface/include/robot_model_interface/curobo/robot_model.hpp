#pragma once

#include <robot_model_interface/robot_model.hpp>
#include <curobo_robot_runtime/kinematics_params.h>

namespace robot_model_interface
{
class CuRoboRobotModel final : public RobotModelInterface
{
public:
  explicit CuRoboRobotModel(const robot_config::RobotConfig& config);
  std::size_t joint_dof() const override { return model_.num_dof(); }
  const curobo::robot::KinematicsParams& native_model() const { return model_; }
  // cuRobo keeps the base pose outside its scalar joint vector.
  curobo::robot::KinematicsParams native_model_at(const curobo::robot::Pose& world_from_base) const;

private:
  curobo::robot::KinematicsParams model_;
};
}  // namespace robot_model_interface
