#pragma once

#include <common/cartesian_target.hpp>

#include <array>
#include <cstddef>
#include <string>
#include <string_view>
#include <variant>
#include <vector>

namespace robot_solver_interface
{
class MobileManipulatorWbcModel;

struct CartesianTask
{
  std::size_t frame_index;  // Index in the selected tool_frames().
  CartesianTarget target;
  double position_gain{ 1.0 };
  double orientation_gain{ 1.0 };
};

struct JointPostureTask
{
  Eigen::VectorXd q_reference;                // One reference per selected column, in the same order.
  std::vector<Eigen::Index> joint_indices{};  // Empty selects all active coordinates.
  double gain{ 1.0 };
};

struct ManipulabilityTask
{
  std::size_t frame_index;
  std::vector<Eigen::Index> joint_indices;  // Active columns in serial chain order, shoulder to wrist.
  double gain{ 1.0 };                       // Desired arm velocity = gain * gradient.
};

// Penalize the full decision velocity, including the mobile base when selected.
struct RegularizationTask
{
  double smoothing_weight{};  // Additional cost on changes from the last accepted velocity.
};

struct MobileManipulatorWbcTask
{
  using Cartesian = CartesianTask;
  using Posture = JointPostureTask;

  struct BaseVelocity
  {
    Eigen::Vector3d twist;  // Body vx, vy, wz. Requires a mobile base in the selection.
  };

  std::variant<CartesianTask, JointPostureTask, BaseVelocity, RegularizationTask, ManipulabilityTask> target;
  double weight{ 1.0 };       // Relative cost within a weighted solve.
  std::size_t priority{ 0 };  // Lower values are solved first in a hierarchy.
};

// Configured left/right TCPs for the backend's KinematicsSelection.
std::array<std::string, 2> whole_body_tracking_frames();

// Load whole_body_tracking.yaml at setup. Nonempty frame arguments override the configured TCPs.
// Supply an active-order reference containing the held waist and nominal arm posture.
// Inactive parts are omitted. Order: selected TCPs, waist, arms, regularization, manipulability.
// Update Cartesian targets in place during tracking. No base velocity target is imposed.
std::vector<MobileManipulatorWbcTask>
make_whole_body_tracking_tasks(const MobileManipulatorWbcModel& model, const CartesianTarget& left,
                               const CartesianTarget& right, Eigen::Ref<const Eigen::VectorXd> q_reference,
                               std::string_view left_frame = {}, std::string_view right_frame = {});

}  // namespace robot_solver_interface
