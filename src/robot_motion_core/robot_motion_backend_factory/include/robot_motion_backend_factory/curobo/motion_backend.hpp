#pragma once

#include <robot_kinematics_interface/curobo/kinematics.hpp>
#include <robot_model_interface/curobo/robot_model.hpp>
#include <robot_motion_backend_factory/motion_backend.hpp>
#include <robot_scene_manager_interface/curobo/scene_manager.hpp>

namespace robot_motion_backend_factory
{
class CuRoboMotionBackend final : public MotionBackend
{
public:
  explicit CuRoboMotionBackend(robot_model_interface::RobotDescription description,
                               const robot_kinematics_interface::KinematicsSelection& selection = {})
    : MotionBackend(std::move(description)), model_(selection.tool_frames), selection_(selection)
  {
    model_.load(this->description());
  }

  const robot_model_interface::CuRoboRobotModel& robot_model() const override { return model_; }

  robot_kinematics_interface::KinematicsInterface& kinematics() override
  {
    std::call_once(kinematics_once_, [this] {
      kinematics_ = robot_kinematics_interface::make_curobo_kinematics(model_, selection_);
    });
    return *kinematics_;
  }

  std::unique_ptr<robot_kinematics_interface::KinematicsInterface> create_kinematics(
      robot_kinematics_interface::KinematicsSelection selection) const override
  {
    return robot_kinematics_interface::make_curobo_kinematics(description(), model_.device_ordinal(), std::move(selection));
  }

private:
  std::unique_ptr<robot_scene_manager_interface::SceneManagerInterface> create_scene_manager() const override
  {
    return std::make_unique<robot_scene_manager_interface::CuRoboSceneManager>(description());
  }
  robot_model_interface::CuRoboRobotModel model_;
  robot_kinematics_interface::KinematicsSelection selection_;
  std::once_flag kinematics_once_;
  std::unique_ptr<robot_kinematics_interface::KinematicsInterface> kinematics_;
};
}  // namespace robot_motion_backend_factory
