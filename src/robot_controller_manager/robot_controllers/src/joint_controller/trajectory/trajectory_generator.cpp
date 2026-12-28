#include <robot_controllers/joint_controller/trajectory/trajectory_generator.hpp>

#include <algorithm>
#include <cmath>
#include <stdexcept>

namespace robot_controllers
{
std::unique_ptr<TrajectoryGenerator> make_ruckig_generator(const robot_config::ControllerConfig& config);
std::unique_ptr<TrajectoryGenerator> make_jtc_generator(const robot_config::ControllerConfig& config);

std::unique_ptr<TrajectoryGenerator> TrajectoryGenerator::create(const robot_config::ControllerConfig& config)
{
  switch(config.control_mode)
  {
    case robot_config::ControlMode::kDirect:
      return nullptr;
    case robot_config::ControlMode::kRuckig:
      return make_ruckig_generator(config);
    case robot_config::ControlMode::kJtc:
      return make_jtc_generator(config);
  }
  throw std::invalid_argument("Unknown joint control mode");
}

TrajectoryGenerator::TrajectoryGenerator(std::size_t dof) : goal_(dof)
{
  if(dof == 0)
  {
    throw std::invalid_argument("Empty trajectory group");
  }
}

void TrajectoryGenerator::reset()
{
  planned_ = false;
}

bool TrajectoryGenerator::update(double period, std::span<const robot_motion_hardware::JointCommand> targets,
                                 std::span<JointMotionState> state)
{
  if(!std::isfinite(period) || period < 0 || state.size() != goal_.size() || targets.size() != goal_.size())
  {
    return false;
  }
  // Identical motion targets are heartbeats. Gain and feedforward changes do not restart the segment.
  bool changed = !planned_;
  for(std::size_t i = 0; i < goal_.size(); ++i)
  {
    if(!targets[i].valid() || !std::isfinite(state[i].position) || !std::isfinite(state[i].velocity) ||
       !std::isfinite(state[i].acceleration))
    {
      return false;
    }
    changed |= targets[i].position != goal_[i].position || targets[i].velocity != goal_[i].velocity;
  }
  if(changed)
  {
    planned_ = false;
    for(std::size_t i = 0; i < goal_.size(); ++i)
    {
      goal_[i] = { targets[i].position, targets[i].velocity, 0.0 };
    }
    duration_ = plan(state, goal_);
    if(!std::isfinite(duration_) || duration_ < 0)
    {
      return false;
    }
    elapsed_ = 0;
    planned_ = true;
  }
  elapsed_ = std::min(elapsed_ + period, duration_);
  if(elapsed_ >= duration_)
  {
    std::copy(goal_.begin(), goal_.end(), state.begin());
  }
  else
  {
    sample(elapsed_, state);
  }
  return std::all_of(state.begin(), state.end(), [](const JointMotionState& joint) {
    return std::isfinite(joint.position) && std::isfinite(joint.velocity) && std::isfinite(joint.acceleration);
  });
}
}  // namespace robot_controllers
