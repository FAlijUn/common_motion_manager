#pragma once

#include <memory>

#include <robot_common/robot_config.hpp>
#include <robot_motion_backend_factory/motion_backend.hpp>

namespace robot_motion_backend_factory
{
using robot_model_interface::RobotDescription;
using robot_model_interface::RobotModelInterface;

// Read and validate the model independently of any planning backend.
RobotDescription load_description(const robot_common::RobotConfig& config);

// A CPU-only workspace for synchronous control, independent of the shared collision scene.
std::unique_ptr<robot_kinematics_interface::KinematicsInterface> make_cpu_kinematics(
    const RobotDescription& description, robot_kinematics_interface::KinematicsSelection selection);

// Selects the backend named in the robot configuration.
class RobotMotionBackendFactory
{
public:
  virtual ~RobotMotionBackendFactory() = default;
  std::unique_ptr<MotionBackend> load_backend(const robot_common::RobotConfig& config) const;
  std::unique_ptr<MotionBackend> load_backend(const robot_common::RobotConfig& config,
                                              const robot_kinematics_interface::KinematicsSelection& selection) const;
  std::unique_ptr<RobotModelInterface> load_model(const robot_common::RobotConfig& config) const;

protected:
  virtual std::unique_ptr<RobotModelInterface> create_model(const robot_common::RobotConfig& config) const;
};
}  // namespace robot_motion_backend_factory
