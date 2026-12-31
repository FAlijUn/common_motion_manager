#include <robot_controllers/joint_controller/trajectory/trajectory_generator.hpp>

namespace robot_controllers
{
namespace
{
// Humble JTC spline interpolation for endpoints with position and velocity but no acceleration.
class JtcGenerator final : public TrajectoryGenerator
{
public:
  explicit JtcGenerator(const robot_config::ControllerConfig& config)
    : TrajectoryGenerator(config.joints.size()), curves_(config.joints.size())
  {
  }

private:
  struct Cubic
  {
    double position;
    double velocity;
    double quadratic;
    double cubic;
  };

  double plan(std::span<const JointMotionState> start, std::span<const JointMotionState> goal,
              double duration) override
  {
    if(duration <= 0.0)
    {
      return -1.0;
    }
    for(std::size_t i = 0; i < curves_.size(); ++i)
    {
      const double slope = (goal[i].position - start[i].position) / duration;
      curves_[i] = { start[i].position, start[i].velocity,
                     (3.0 * slope - 2.0 * start[i].velocity - goal[i].velocity) / duration,
                     (start[i].velocity + goal[i].velocity - 2.0 * slope) / (duration * duration) };
    }
    return duration;
  }

  void sample(double t, std::span<JointMotionState> state) override
  {
    for(std::size_t i = 0; i < curves_.size(); ++i)
    {
      const auto& c = curves_[i];
      state[i].position = c.position + t * (c.velocity + t * (c.quadratic + t * c.cubic));
      state[i].velocity = c.velocity + t * (2.0 * c.quadratic + 3.0 * t * c.cubic);
      state[i].acceleration = 2.0 * c.quadratic + 6.0 * t * c.cubic;
    }
  }

  std::vector<Cubic> curves_;
};
}  // namespace

std::unique_ptr<TrajectoryGenerator> make_jtc_generator(const robot_config::ControllerConfig& config)
{
  return std::make_unique<JtcGenerator>(config);
}
}  // namespace robot_controllers
