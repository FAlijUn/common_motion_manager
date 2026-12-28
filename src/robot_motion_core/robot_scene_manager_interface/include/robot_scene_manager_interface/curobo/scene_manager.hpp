#pragma once

#include <robot_scene_manager_interface/scene_manager.hpp>

#include <curobo_robot_runtime/scene.h>
#include <robot_model_interface/robot_model.hpp>


namespace robot_scene_manager_interface
{
// Native world used by this in-process collision backend.
class CuRoboSceneManagerInterface : public SceneManagerInterface
{
public:
  virtual const curobo::robot::Scene& native_scene() const = 0;
};

class CuRoboSceneManager final : public CuRoboSceneManagerInterface
{
public:
  explicit CuRoboSceneManager(const robot_model_interface::RobotDescription& description,
                              const curobo::robot::SceneConfig& config = {});
  ~CuRoboSceneManager() override;
  void add_object(const SceneObject& object) override;
  void move_object(const std::string& id, const Eigen::Isometry3d& pose) override;
  void remove_object(const std::string& id) override;
  Eigen::Isometry3d object_pose(const std::string& id) const override;
  void attach_object(const std::string& id, const std::string& link,
                     const std::vector<std::string>& touch_links = {}) override;
  void detach_object(const std::string& id) override;
  void set_joint_positions(const std::map<std::string, double>& positions) override;
  void set_collision_allowed(const std::string& first, const std::string& second, bool allowed) override;
  std::vector<SceneBox> world_boxes() const override;
  bool in_collision() override;
  const robot_collision_interface::CollisionStateQuery& collision_query() const override;
  // Borrowed for the lifetime of this manager. All mutations go through the manager.
  const curobo::robot::Scene& native_scene() const override;

private:
  struct Impl;
  std::unique_ptr<Impl> impl_;
};
}  // namespace robot_scene_manager_interface
