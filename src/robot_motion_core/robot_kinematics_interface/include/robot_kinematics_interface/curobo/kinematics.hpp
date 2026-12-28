#pragma once

#include <robot_kinematics_interface/kinematics.hpp>
#include <memory>

namespace curobo::robot { class DifferentialIk; struct DifferentialIkConfig; }
namespace robot_model_interface { class CuRoboRobotModel; struct RobotDescription; }

namespace robot_kinematics_interface
{
// Bind a GPU LM workspace to the evaluator's native model, active columns and selected TCPs.
// The evaluator must outlive the returned workspace.
std::unique_ptr<curobo::robot::DifferentialIk> make_curobo_differential_ik(const KinematicsInterface& evaluator);
std::unique_ptr<curobo::robot::DifferentialIk> make_curobo_differential_ik(
    const KinematicsInterface& evaluator, const curobo::robot::DifferentialIkConfig& config);
// The loaded model must outlive the evaluator and retain its native model.
std::unique_ptr<KinematicsInterface> make_curobo_kinematics(
    const robot_model_interface::CuRoboRobotModel& model, KinematicsSelection selection = {});
// Bind arbitrary TCPs in an independently owned cuRobo kernel.
std::unique_ptr<KinematicsInterface> make_curobo_kinematics(
    const robot_model_interface::RobotDescription& description, int device, KinematicsSelection selection);
}  // namespace robot_kinematics_interface
