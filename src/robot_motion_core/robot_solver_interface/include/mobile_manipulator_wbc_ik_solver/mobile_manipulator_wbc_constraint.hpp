#pragma once

#include <common/joint_limits.hpp>

#include <string>

namespace robot_solver_interface
{
class MobileManipulatorWbcModel;

// Hard bounds on the solver velocity. Equal bounds express an equality.
struct MobileManipulatorWbcVelocityConstraint
{
  Eigen::MatrixXd matrix;
  Eigen::VectorXd lower, upper;  // lower <= matrix * velocity <= upper
};

// Resolve whole_body_tracking.yaml by name at setup, using backend.description().urdf_xml.
// Pass the returned active-order bounds as MobileManipulatorWbcIkRequest::limits.
JointLimits make_whole_body_tracking_limits(const MobileManipulatorWbcModel& model, const std::string& urdf_xml);
}  // namespace robot_solver_interface
