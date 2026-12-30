#pragma once

#include <robot_config/robot_config.hpp>
#include <urdf/model.h>

#include <filesystem>
#include <memory>
#include <string>
#include <vector>

namespace robot_model_interface
{
using robot_config::BaseType;

struct RobotDescription
{
  std::filesystem::path source_path;
  std::string urdf_xml;
  std::string robot_name;
};

class RobotModelInterface
{
public:
  virtual ~RobotModelInterface() = default;

  const RobotDescription& description() const { return description_; }
  // Export a world-rooted URDF for consumers that understand floating joints.
  RobotDescription world_description() const;
  const urdf::Model& urdf_model() const { return *urdf_; }
  // Shared hardware and feedback order, independent of backend joint indices.
  const std::vector<std::string>& actuated_joint_names() const noexcept { return actuated_joint_names_; }
  static constexpr const char* world_frame = "world";
  static constexpr const char* base_joint = "world_joint";
  const std::string& base_link() const { return urdf_->getRoot()->name; }
  BaseType base_type() const { return base_type_; }
  bool is_floating_base() const { return base_type_ == BaseType::kFloating; }
  virtual std::size_t joint_dof() const = 0;
  std::size_t base_dof() const { return is_floating_base() ? 6 : 0; }
  std::size_t total_dof() const { return joint_dof() + base_dof(); }
  std::size_t dof() const { return joint_dof(); }  // Existing callers count robot joints only.

protected:
  explicit RobotModelInterface(const robot_config::RobotConfig& config);
  std::shared_ptr<urdf::Model> urdf_;

private:
  BaseType base_type_;
  RobotDescription description_;
  std::vector<std::string> actuated_joint_names_;
};

class RobotModelFactory
{
public:
  static std::unique_ptr<RobotModelInterface> create(const robot_config::RobotConfig& config);
};
}  // namespace robot_model_interface
