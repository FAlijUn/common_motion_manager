#pragma once

#include <robot_kinematics_interface/moveit/kinematics.hpp>
#include <robot_model_interface/moveit/robot_model.hpp>
#include <robot_motion_backend_factory/motion_backend.hpp>
#include <robot_scene_manager_interface/moveit/scene_manager.hpp>

namespace robot_motion_backend_factory
{
class MoveItMotionBackend final : public MotionBackend
{
public:
  explicit MoveItMotionBackend(robot_model_interface::RobotDescription description,
                               const robot_kinematics_interface::KinematicsSelection& selection = {})
    : MotionBackend(std::move(description)), selection_(selection)
  {
    model_.load(this->description());
  }

  const robot_model_interface::MoveItRobotModel& robot_model() const override { return model_; }

  robot_kinematics_interface::KinematicsInterface& kinematics() override
  {
    std::call_once(kinematics_once_, [this] {
      kinematics_ = robot_kinematics_interface::make_moveit_kinematics(model_, selection_);
    });
    return *kinematics_;
  }

  std::unique_ptr<robot_kinematics_interface::KinematicsInterface> create_kinematics(
      robot_kinematics_interface::KinematicsSelection selection) const override
  {
    return robot_kinematics_interface::make_moveit_kinematics(model_, std::move(selection));
  }

private:
  std::unique_ptr<robot_scene_manager_interface::SceneManagerInterface> create_scene_manager() const override
  {
    return std::make_unique<robot_scene_manager_interface::MoveItSceneManager>(robot_model());
  }
  robot_model_interface::MoveItRobotModel model_;
  robot_kinematics_interface::KinematicsSelection selection_;
  std::once_flag kinematics_once_;
  std::unique_ptr<robot_kinematics_interface::KinematicsInterface> kinematics_;
};
}  // namespace robot_motion_backend_factory
