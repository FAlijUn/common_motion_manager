#include <robot_controllers/joint_controller/trajectory/trajectory_generator.hpp>

#include <algorithm>
#include <cmath>
#include <stdexcept>

namespace robot_controllers
{
std::unique_ptr<TrajectoryGenerator> make_ruckig_generator(const robot_config::ControllerConfig& config);
std::unique_ptr<TrajectoryGenerator> make_jtc_generator(const robot_config::ControllerConfig& config);

std::unique_ptr<TrajectoryGenerator> TrajectoryGenerator::create(const robot_config::ControllerConfig& config,
                                                                  robot_common::ControlMode mode)
{
  switch(mode)
  {
    case robot_common::ControlMode::kDirect:
      return nullptr;
    case robot_common::ControlMode::kRuckig:
      return make_ruckig_generator(config);
    case robot_common::ControlMode::kJtc:
      return make_jtc_generator(config);
  }
  throw std::invalid_argument("Unknown trajectory mode");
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
                                 std::span<JointMotionState> state, double minimum_duration)
{
  if(!std::isfinite(period) || period < 0 || !std::isfinite(minimum_duration) || minimum_duration < 0 ||
     state.size() != goal_.size() || targets.size() != goal_.size())
  {
    return false;
  }
  // Identical motion targets are heartbeats. Gain and feedforward changes do not restart the segment.
  bool changed = !planned_ || minimum_duration != minimum_duration_;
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
    minimum_duration_ = minimum_duration;
    duration_ = plan(state, goal_, minimum_duration);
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
