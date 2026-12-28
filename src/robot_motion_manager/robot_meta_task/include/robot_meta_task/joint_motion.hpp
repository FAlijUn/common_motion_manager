#pragma once

#include <hardware_interface/resource_manager.hpp>

#include <span>
#include <string>
#include <vector>

namespace robot_meta_task
{
struct JointTarget
{
  std::string joint;
  double position{};
  double kp{};
  double kd{};
  double effort{};
  double velocity{};
};

struct JointGroupTarget
{
  std::string controller;
  std::vector<JointTarget> joints;
};

// One instance owns the references and feedback of one complete controller group.
class JointMotion
{
public:
  JointMotion(hardware_interface::ResourceManager& hardware, const JointGroupTarget& group);
  void capture_positions(std::span<JointTarget> targets) const;
  void command(std::span<const JointTarget> targets);
  void clear();
  bool settled(std::span<const JointTarget> targets, double position_tolerance, double velocity_tolerance) const;

private:
  void check_targets(std::span<const JointTarget> targets) const;

  struct Joint
  {
    std::string name;
    hardware_interface::LoanedStateInterface position;
    hardware_interface::LoanedStateInterface velocity;
    hardware_interface::LoanedCommandInterface q;
    hardware_interface::LoanedCommandInterface dq;
    hardware_interface::LoanedCommandInterface effort;
    hardware_interface::LoanedCommandInterface kp;
    hardware_interface::LoanedCommandInterface kd;
  };
  std::vector<Joint> joints_;
};
}  // namespace robot_meta_task
