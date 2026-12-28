#include <mobile_manipulator_wbc_ik_solver/moveit/task/linearize_tasks.hpp>

#include <algorithm>
#include <cmath>
#include <stdexcept>

namespace robot_solver_interface::moveit
{
namespace
{
bool valid_gain(double gain)
{
  return std::isfinite(gain) && gain >= 0.;
}

bool valid_pose(const Eigen::Isometry3d& pose)
{
  return pose.matrix().allFinite() && pose.linear().isUnitary(1e-5) &&
         std::abs(pose.linear().determinant() - 1.) < 1e-5 &&
         pose.matrix().row(3).isApprox(Eigen::RowVector4d(0., 0., 0., 1.), 1e-8);
}

struct Linearize
{
  const MobileManipulatorWbcModel& model;
  std::span<const robot_kinematics_interface::FrameKinematics> frames;
  LinearizedTask& out;

  void operator()(const CartesianTask& task) const
  {
    if(task.frame_index >= frames.size() || !valid_gain(task.position_gain) || !valid_gain(task.orientation_gain) ||
       (task.target.root_T_tcp && !valid_pose(*task.target.root_T_tcp)))
    {
      throw std::invalid_argument("Invalid Cartesian task frame, feedback gain or pose");
    }
    const auto& frame = frames[task.frame_index];
    if(!valid_pose(frame.root_T_tcp) || frame.jacobian.cols() != model.q_active().size())
    {
      throw std::runtime_error("Invalid WBC frame kinematics");
    }
    // Preserve all columns, including the body-frame base velocity columns.
    out.A = frame.jacobian;
    out.b = task.target.feedforward_twist;
    if(task.target.root_T_tcp)
    {
      const auto& goal = *task.target.root_T_tcp;
      const Eigen::AngleAxisd rotation(goal.linear() * frame.root_T_tcp.linear().transpose());
      out.b.head<3>() += task.position_gain * (goal.translation() - frame.root_T_tcp.translation());
      out.b.tail<3>() += task.orientation_gain * rotation.angle() * rotation.axis();
    }
  }

  void operator()(const JointPostureTask& task) const
  {
    const auto& q = model.q_active();
    const auto& indices = task.joint_indices;
    const Eigen::Index rows = indices.empty() ? q.size() : static_cast<Eigen::Index>(indices.size());
    if(task.q_reference.size() != rows || !valid_gain(task.gain))
    {
      throw std::invalid_argument("Invalid joint posture reference size or gain");
    }
    out.A.setZero(rows, q.size());
    out.b.resize(rows);
    const auto [x, y, yaw] = model.base_indices();
    for(Eigen::Index i = 0; i < rows; ++i)
    {
      const Eigen::Index j = indices.empty() ? i : indices[i];
      if(j < 0 || j >= q.size() ||
         (!indices.empty() && std::find(indices.begin(), indices.begin() + i, j) != indices.begin() + i))
      {
        throw std::invalid_argument("Invalid or duplicate joint posture column");
      }
      if(j == x || j == y)
      {
        // A full posture reference uses world positions, while the solver uses body velocities.
        const auto rotation = Eigen::Rotation2Dd(q[yaw]).toRotationMatrix();
        out.A(i, x) = rotation(j == x ? 0 : 1, 0);
        out.A(i, y) = rotation(j == x ? 0 : 1, 1);
      }
      else
      {
        out.A(i, j) = 1.;
      }
      const double error = task.q_reference[i] - q[j];
      out.b[i] = task.gain * (j == yaw ? std::atan2(std::sin(error), std::cos(error)) : error);
    }
  }

  void operator()(const ManipulabilityTask& task) const
  {
    if(!valid_gain(task.gain))
    {
      throw std::invalid_argument("Invalid manipulability gain");
    }
    const auto metric = model.manipulability(task.frame_index, task.joint_indices);
    out.A.setZero(metric.gradient.size(), model.q_active().size());
    for(Eigen::Index i = 0; i < metric.gradient.size(); ++i)
    {
      out.A(i, task.joint_indices[i]) = 1.;
    }
    out.b = task.gain * metric.gradient;
  }

  void operator()(const RegularizationTask&) const
  {
    const auto n = model.q_active().size();
    out.A.setIdentity(n, n);
    out.b.setZero(n);
  }

  void operator()(const MobileManipulatorWbcTask::BaseVelocity& task) const
  {
    if(!model.has_base())
    {
      throw std::invalid_argument("Base velocity task requires an active planar base");
    }
    out.A.setZero(3, model.q_active().size());
    const auto columns = model.base_indices();
    for(Eigen::Index i = 0; i < 3; ++i)
    {
      out.A(i, columns[i]) = 1.;
    }
    out.b = task.twist;
  }
};
}  // namespace

void linearize_tasks(MobileManipulatorWbcModel& model, const MobileManipulatorWbcState& state,
                     std::span<const MobileManipulatorWbcTask> tasks, std::span<LinearizedTask> output,
                     std::span<const double> reference)
{
  if(tasks.size() != output.size())
  {
    throw std::invalid_argument("Expected one output per WBC task");
  }
  const auto frames = model.evaluate(state, reference);
  for(std::size_t i = 0; i < tasks.size(); ++i)
  {
    const auto& task = tasks[i];
    if(!std::isfinite(task.weight) || task.weight <= 0.)
    {
      throw std::invalid_argument("WBC task weight must be positive and finite");
    }
    auto& result = output[i];
    std::visit(Linearize{ model, frames, result }, task.target);
    if(!result.A.allFinite() || !result.b.allFinite())
    {
      throw std::invalid_argument("Non-finite WBC task matrix or target");
    }
    result.weight = task.weight;
    result.priority = task.priority;
  }
}
}  // namespace robot_solver_interface::moveit
