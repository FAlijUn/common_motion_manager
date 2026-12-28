#pragma once

#include <robot_collision_interface/collision_checker.hpp>
#include <Eigen/Geometry>
#include <atomic>
#include <map>
#include <memory>
#include <string>
#include <variant>
#include <vector>

namespace robot_scene_manager_interface
{
struct Sphere { double radius; };
struct Box { Eigen::Vector3d dimensions; };
struct Cylinder { double radius, height; };
using Geometry = std::variant<Sphere, Box, Cylinder>;

struct SceneObject
{
  std::string id;
  Geometry geometry;
  Eigen::Isometry3d pose = Eigen::Isometry3d::Identity();  // Object in scene frame, metres.
};

struct SceneBox
{
  Eigen::Isometry3d pose;
  Eigen::Vector3d half_size;
  std::string id;
};

// An instance is externally synchronized. Invalid object transitions throw.
class SceneManagerInterface
{
public:
  std::size_t revision() const { return revision_->load(); }
  // Readers can invalidate a checked command without locking or retaining the scene.
  std::shared_ptr<const std::atomic_size_t> revision_token() const { return revision_; }
  SceneManagerInterface() = default;
  SceneManagerInterface(const SceneManagerInterface&) = delete;
  SceneManagerInterface& operator=(const SceneManagerInterface&) = delete;
  virtual ~SceneManagerInterface() = default;
  virtual void add_object(const SceneObject& object) = 0;
  virtual void move_object(const std::string& id, const Eigen::Isometry3d& pose) = 0;
  virtual void remove_object(const std::string& id) = 0;
  virtual Eigen::Isometry3d object_pose(const std::string& id) const = 0;
  virtual void attach_object(const std::string& id, const std::string& link,
                             const std::vector<std::string>& touch_links = {}) = 0;
  virtual void detach_object(const std::string& id) = 0;
  // Partial update of independent positions. Unspecified joints retain their state.
  virtual void set_joint_positions(const std::map<std::string, double>& positions) = 0;
  virtual void set_collision_allowed(const std::string& first, const std::string& second, bool allowed) = 0;
  virtual std::vector<SceneBox> world_boxes() const = 0;
  virtual bool in_collision() = 0;
  // The query shares the live scene and is valid for the lifetime of this manager.
  virtual const robot_collision_interface::CollisionStateQuery& collision_query() const = 0;
  bool in_collision_at(const robot_collision_interface::JointPositions& positions) const
  {
    return collision_query().in_collision_at(positions);
  }
protected:
  void scene_changed() { ++*revision_; }

private:
  std::shared_ptr<std::atomic_size_t> revision_ = std::make_shared<std::atomic_size_t>(0);
};
}  // namespace robot_scene_manager_interface
