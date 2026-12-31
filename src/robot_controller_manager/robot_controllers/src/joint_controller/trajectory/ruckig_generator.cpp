#include <robot_controllers/joint_controller/trajectory/trajectory_generator.hpp>

#include <ruckig/ruckig.hpp>

#include <algorithm>
#include <cmath>
#include <optional>
#include <stdexcept>

namespace robot_controllers
{
namespace
{
class RuckigGenerator final : public TrajectoryGenerator
{
public:
  explicit RuckigGenerator(const robot_config::ControllerConfig& config)
    : TrajectoryGenerator(config.joints.size())
    , solver_(config.joints.size())
    , input_(config.joints.size())
    , trajectory_(config.joints.size())
    , position_(config.joints.size())
    , velocity_(config.joints.size())
    , acceleration_(config.joints.size())
  {
    const auto& limits = config.trajectory;
    for(const auto* values : { &limits.max_velocity, &limits.max_acceleration, &limits.max_jerk })
    {
      if(values->size() != config.joints.size() ||
         !std::all_of(values->begin(), values->end(), [](double v) { return std::isfinite(v) && v > 0; }))
      {
        throw std::invalid_argument("Invalid Ruckig joint limits");
      }
    }
    input_.max_velocity = limits.max_velocity;
    // Respect the group command cap while planning, before the downstream output check.
    for(auto& velocity : input_.max_velocity)
    {
      velocity = std::min(velocity, config.max_velocity);
    }
    input_.max_acceleration = limits.max_acceleration;
    input_.max_jerk = limits.max_jerk;
    input_.synchronization = ruckig::Synchronization::Time;
  }

private:
  double plan(std::span<const JointMotionState> start, std::span<const JointMotionState> goal,
              double minimum_duration) override
  {
    input_.minimum_duration = minimum_duration > 0 ? std::optional<double>(minimum_duration) : std::nullopt;
    for(std::size_t i = 0; i < start.size(); ++i)
    {
      input_.current_position[i] = start[i].position;
      input_.current_velocity[i] = start[i].velocity;
      input_.current_acceleration[i] = start[i].acceleration;
      input_.target_position[i] = goal[i].position;
      input_.target_velocity[i] = goal[i].velocity;
      input_.target_acceleration[i] = goal[i].acceleration;
    }
    if(solver_.calculate(input_, trajectory_) != ruckig::Result::Working)
    {
      return -1.0;
    }
    return trajectory_.get_duration();
  }

  void sample(double elapsed, std::span<JointMotionState> state) override
  {
    trajectory_.at_time(elapsed, position_, velocity_, acceleration_);
    for(std::size_t i = 0; i < state.size(); ++i)
    {
      state[i] = { position_[i], velocity_[i], acceleration_[i] };
    }
  }

  ruckig::Ruckig<ruckig::DynamicDOFs> solver_;
  ruckig::InputParameter<ruckig::DynamicDOFs> input_;
  ruckig::Trajectory<ruckig::DynamicDOFs> trajectory_;
  std::vector<double> position_;
  std::vector<double> velocity_;
  std::vector<double> acceleration_;
};
}  // namespace

std::unique_ptr<TrajectoryGenerator> make_ruckig_generator(const robot_config::ControllerConfig& config)
{
  return std::make_unique<RuckigGenerator>(config);
}
}  // namespace robot_controllers
