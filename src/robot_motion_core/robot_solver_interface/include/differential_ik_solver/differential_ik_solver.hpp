#pragma once

#include <common/cartesian_target.hpp>
#include <common/joint_limits.hpp>
#include <common/step_status.hpp>

#include <functional>
#include <limits>
#include <memory>
#include <optional>
#include <span>
#include <string_view>

namespace robot_kinematics_interface { class KinematicsInterface; }

namespace robot_solver_interface
{
struct DifferentialIkRequest
{
  // Full joint order. q_seed is the integration reference for the command.
  Eigen::VectorXd q_seed;
  std::optional<Eigen::VectorXd> q_measured;
  Eigen::VectorXd dq_last_accepted;  // Active joint order.
  double dt_seconds;
  std::span<const CartesianTarget> targets;  // KinematicsInterface::tool_frames() order.
  const JointLimits& limits;
  std::optional<Eigen::VectorXd> posture_reference{};  // Optional active joint posture, projected into the null space.
  // Optional output filter in active joint order. Joint and TCP limits are reapplied before integration.
  std::function<void(Eigen::VectorXd&)> filter_velocity{};
  Eigen::VectorXd ddq_last_accepted{};  // Empty at servo reset.
  Eigen::VectorXd dq_measured{};  // Active joint order. Required by the cuRobo joint servo.
  // Maximum command displacement from feedback for the jerk-limited cuRobo servo.
  double max_command_lead = std::numeric_limits<double>::infinity();
};

struct DifferentialIkResult
{
  StepStatus status{StepStatus::invalid_input};
  Eigen::VectorXd q_cmd, dq_cmd;  // Active joint order. Valid on success.
};

class DifferentialIkSolver
{
public:
  virtual ~DifferentialIkSolver() = default;
  // One control step. Success indicates a usable command, not pose convergence.
  virtual DifferentialIkResult step(robot_kinematics_interface::KinematicsInterface& kinematics,
                                    const DifferentialIkRequest& request) = 0;
};

// Existing entry point for the MoveIt Jacobian strategies.
std::unique_ptr<DifferentialIkSolver> make_differential_ik_solver(std::string_view strategy);
}  // namespace robot_solver_interface
