#pragma once

#include <robot_scene_manager_interface/scene_manager.hpp>
#include <moveit/planning_scene/planning_scene.h>

namespace robot_model_interface { class MoveItRobotModel; }

namespace robot_scene_manager_interface
{
class MoveItSceneManager final : public SceneManagerInterface
{
public:
  explicit MoveItSceneManager(const robot_model_interface::MoveItRobotModel& model);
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
  const robot_collision_interface::CollisionStateQuery& collision_query() const override { return query_; }

  // In-process access. Callers sharing a scene between threads must synchronize access.
  planning_scene::PlanningScenePtr native_scene() { return scene_; }
  planning_scene::PlanningSceneConstPtr native_scene() const { return scene_; }

private:
  class StateQuery final : public robot_collision_interface::CollisionStateQuery
  {
  public:
    explicit StateQuery(const planning_scene::PlanningScenePtr& scene) : scene_(scene) {}
    bool in_collision_at(const robot_collision_interface::JointPositions& positions) const override;
    bool violates_clearance(const robot_collision_interface::JointPositions& positions, double metres) const override;
    robot_collision_interface::ClearanceViolations clearance_violations(
        const robot_collision_interface::JointPositions& positions, double metres) const override;
    bool in_collision_except(const robot_collision_interface::JointPositions& positions,
                             const robot_collision_interface::ContactPairs& pairs) const override;

  private:
    planning_scene::PlanningSceneConstPtr scene_;
  };

  planning_scene::PlanningScenePtr scene_;
  StateQuery query_;
};
}  // namespace robot_scene_manager_interface
