#pragma once

#include <robot_model_interface/robot_model.hpp>

#include <robot_kinematics_interface/kinematics.hpp>

#include <robot_scene_manager_interface/scene_manager.hpp>

#include <memory>
#include <mutex>
#include <optional>
#include <utility>

namespace robot_motion_backend_factory
{
class MotionBackend
{
public:
  virtual ~MotionBackend() = default;
  const robot_model_interface::RobotDescription& description() const { return description_; }
  virtual const robot_model_interface::RobotModelInterface& robot_model() const = 0;
  virtual robot_kinematics_interface::KinematicsInterface& kinematics() = 0;

  // Independent FK/Jacobian workspace for a task-specific joint and TCP selection.
  virtual std::unique_ptr<robot_kinematics_interface::KinematicsInterface> create_kinematics(
      robot_kinematics_interface::KinematicsSelection selection) const = 0;

  robot_collision_interface::CollisionChecker collision_checker(robot_collision_interface::SamplingConfig config = {})
  {
    return robot_collision_interface::CollisionChecker(scene_manager().collision_query(), config, &scene_mutex_);
  }

  // Hold across multi-sample queries to plan against a consistent scene.
  std::unique_lock<std::mutex> lock_scene() { return std::unique_lock(scene_mutex_); }
  std::size_t scene_revision() { return scene_manager().revision(); }

  std::vector<robot_scene_manager_interface::SceneBox> world_boxes()
  {
    std::lock_guard lock(scene_mutex_);
    return scene_manager().world_boxes();
  }

  // Per-session copy for slide projection. A busy scene never stalls a follow tick.
  struct BoxSnapshot
  {
    std::optional<std::size_t> revision;
    std::vector<robot_scene_manager_interface::SceneBox> boxes;
  };

  bool try_refresh_boxes(BoxSnapshot& snapshot)
  {
    if(snapshot.revision == scene_revision())
    {
      return true;
    }
    std::unique_lock lock(scene_mutex_, std::try_to_lock);
    if(!lock.owns_lock())
    {
      return false;
    }
    snapshot.boxes = scene_manager().world_boxes();
    snapshot.revision = scene_revision();
    return true;
  }

  void add_collision_object(const robot_scene_manager_interface::SceneObject& object)
  {
    std::lock_guard lock(scene_mutex_);
    scene_manager().add_object(object);
  }

  // Direct scene access requires the caller to exclude concurrent edits and checks.
  robot_scene_manager_interface::SceneManagerInterface& scene_manager()
  {
    std::call_once(scene_once_, [&] { scene_ = create_scene_manager(); });
    return *scene_;
  }

protected:
  virtual std::unique_ptr<robot_scene_manager_interface::SceneManagerInterface> create_scene_manager() const = 0;
  explicit MotionBackend(robot_model_interface::RobotDescription description)
    : description_(std::move(description)) {}

private:
  robot_model_interface::RobotDescription description_;
  std::once_flag scene_once_;
  std::mutex scene_mutex_;
  std::unique_ptr<robot_scene_manager_interface::SceneManagerInterface> scene_;
};

}  // namespace robot_motion_backend_factory
