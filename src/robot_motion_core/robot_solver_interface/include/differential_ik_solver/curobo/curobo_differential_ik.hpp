#pragma once
#include <differential_ik_solver/differential_ik_solver.hpp>

namespace curobo::robot { class DifferentialIk; }

namespace robot_solver_interface::curobo
{
class CuRoboDifferentialIk final : public DifferentialIkSolver
{
public:
  explicit CuRoboDifferentialIk(const robot_kinematics_interface::KinematicsInterface& model);
  ~CuRoboDifferentialIk() override;
  DifferentialIkResult step(robot_kinematics_interface::KinematicsInterface& kinematics,
                            const DifferentialIkRequest& request) override;

private:
  const robot_kinematics_interface::KinematicsInterface& model_;
  DifferentialIkResult servo_step(const DifferentialIkRequest& request, const Eigen::VectorXd& target_q,
                                  const Eigen::VectorXd& actual, const Eigen::VectorXd& command_start) const;
  double position_gain_, velocity_damping_, max_jerk_;
  double ik_dt_;
  std::unique_ptr<::curobo::robot::DifferentialIk> lm_;
};
}  // namespace robot_solver_interface::curobo
