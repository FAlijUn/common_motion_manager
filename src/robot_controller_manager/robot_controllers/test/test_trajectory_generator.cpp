#include <robot_controllers/joint_controller/joint_command_controller.hpp>

#include <gtest/gtest.h>
#include <lifecycle_msgs/msg/state.hpp>

#include <array>
#include <chrono>
#include <cmath>
#include <limits>

namespace
{
TEST(TrajectoryGenerator, JtcCubicMatchesEndpointPositionsAndVelocities)
{
  robot_config::ControllerConfig config;
  config.joints = { "elbow" };
  config.control_mode = robot_config::ControlMode::kJtc;
  config.trajectory.duration = 2;
  auto generator = robot_controllers::TrajectoryGenerator::create(config);
  std::array<robot_controllers::JointMotionState, 1> state{ { { 1, 0.5, 0 } } };
  std::array<robot_motion_hardware::JointCommand, 1> goal{ { { 3, -0.5 } } };
  ASSERT_TRUE(generator->update(0.5, goal, state));
  goal[0].kp = 7.0;
  ASSERT_TRUE(generator->update(0.5, goal, state));
  EXPECT_DOUBLE_EQ(state[0].position, 2.25);
  EXPECT_DOUBLE_EQ(state[0].velocity, 1.5);
  EXPECT_DOUBLE_EQ(state[0].acceleration, -0.5);
  ASSERT_TRUE(generator->update(1.5, goal, state));
  EXPECT_DOUBLE_EQ(state[0].position, 3.0);
  EXPECT_DOUBLE_EQ(state[0].velocity, -0.5);
  ASSERT_TRUE(generator->update(0.5, goal, state));
  EXPECT_DOUBLE_EQ(state[0].position, 3.0);
}

TEST(TrajectoryGenerator, RuckigSynchronizesAxesAndRespectsLimits)
{
  robot_config::ControllerConfig config;
  config.joints = { "shoulder", "elbow" };
  config.control_mode = robot_config::ControlMode::kRuckig;
  config.max_velocity = 0.8;
  config.trajectory.max_velocity = { 1.0, 0.6 };
  config.trajectory.max_acceleration = { 2.0, 1.0 };
  config.trajectory.max_jerk = { 8.0, 4.0 };
  auto generator = robot_controllers::TrajectoryGenerator::create(config);
  std::array<robot_controllers::JointMotionState, 2> state{};
  std::array<robot_motion_hardware::JointCommand, 2> goal{ { { 1.0 }, { -0.2 } } };
  std::array<int, 2> reached{};
  for(int step = 1; step <= 1500; ++step)
  {
    const auto previous = state;
    ASSERT_TRUE(generator->update(0.002, goal, state));
    for(std::size_t i = 0; i < state.size(); ++i)
    {
      EXPECT_LE(std::abs(state[i].velocity), config.trajectory.max_velocity[i] + 1e-9);
      EXPECT_LE(std::abs(state[i].velocity), config.max_velocity + 1e-9);
      EXPECT_LE(std::abs(state[i].acceleration), config.trajectory.max_acceleration[i] + 1e-9);
      EXPECT_LE(std::abs(state[i].acceleration - previous[i].acceleration),
                config.trajectory.max_jerk[i] * 0.002 + 1e-9);
      if(!reached[i] && state[i].position == goal[i].position && state[i].velocity == 0)
      {
        reached[i] = step;
      }
    }
  }
  EXPECT_GT(reached[0], 0);
  EXPECT_EQ(reached[0], reached[1]);
  goal[1].velocity = 1.5;
  EXPECT_FALSE(generator->update(0.002, goal, state));
}

TEST(TrajectoryGenerator, ReplansFromPreviousSampleAndResetsFromFeedback)
{
  for(const auto mode : { robot_config::ControlMode::kJtc, robot_config::ControlMode::kRuckig })
  {
    robot_config::ControllerConfig config;
    config.joints = { "joint" };
    config.control_mode = mode;
    config.trajectory = { 1.0, { 2 }, { 5 }, { 20 } };
    auto generator = robot_controllers::TrajectoryGenerator::create(config);
    std::array<robot_controllers::JointMotionState, 1> state{};
    std::array<robot_motion_hardware::JointCommand, 1> goal{ { { 0.5 } } };
    ASSERT_TRUE(generator->update(0.2, goal, state));
    const auto previous = state.front();
    EXPECT_GT(previous.position, 0);
    goal[0].position = -0.5;
    ASSERT_TRUE(generator->update(0, goal, state));
    EXPECT_NEAR(state[0].position, previous.position, 1e-12);
    EXPECT_NEAR(state[0].velocity, previous.velocity, 1e-12);
    if(mode == robot_config::ControlMode::kRuckig)
    {
      EXPECT_NEAR(state[0].acceleration, previous.acceleration, 1e-12);
    }
    generator->reset();
    state[0] = { 1.0, 0.0, 0.0 };
    ASSERT_TRUE(generator->update(0, goal, state));
    EXPECT_DOUBLE_EQ(state[0].position, 1.0);
    state[0].position = std::numeric_limits<double>::quiet_NaN();
    EXPECT_FALSE(generator->update(0.002, goal, state));
  }
}

class TrajectoryController : public testing::Test
{
protected:
  static void SetUpTestSuite()
  {
    rclcpp::init(0, nullptr);
  }
  static void TearDownTestSuite()
  {
    rclcpp::shutdown();
  }

  void activate(const std::string& name)
  {
    rclcpp::NodeOptions options;
    options.start_parameter_services(false).start_parameter_event_publisher(false);
    ASSERT_EQ(controller.init(name, "", options), controller_interface::return_type::OK);
    ASSERT_EQ(controller.configure().id(), lifecycle_msgs::msg::State::PRIMARY_STATE_INACTIVE);
    ASSERT_TRUE(controller.set_chained_mode(true));
    refs = controller.export_reference_interfaces();
    ASSERT_EQ(refs.size(), 5u);
    ASSERT_EQ(controller.state_interface_configuration().names,
              (std::vector<std::string>{ "elbow/position", "elbow/velocity" }));
    std::vector<hardware_interface::LoanedCommandInterface> commands;
    for(const auto& field : robot_motion_hardware::kCommandFields)
    {
      handles.emplace_back("elbow", field.name, &(output.*field.value));
    }
    for(auto& handle : handles)
    {
      commands.emplace_back(handle);
    }
    std::vector<hardware_interface::LoanedStateInterface> states;
    states.emplace_back(position);
    states.emplace_back(velocity);
    controller.assign_interfaces(std::move(commands), std::move(states));
    ASSERT_EQ(controller.get_node()->activate().id(), lifecycle_msgs::msg::State::PRIMARY_STATE_ACTIVE);
  }

  void frame()
  {
    const std::array values{ 0.6, 0., 1., 20., 0.5 };
    for(std::size_t i = 0; i < values.size(); ++i)
    {
      refs[i].set_value(values[i]);
    }
  }

  controller_interface::return_type step()
  {
    return controller.update(rclcpp::Time(0), rclcpp::Duration(std::chrono::milliseconds(2)));
  }

  double q{ 0.5 };
  double dq{};
  hardware_interface::StateInterface position{ "elbow", "position", &q };
  hardware_interface::StateInterface velocity{ "elbow", "velocity", &dq };
  robot_motion_hardware::JointCommand output;
  std::vector<hardware_interface::CommandInterface> handles;
  std::vector<hardware_interface::CommandInterface> refs;
  robot_controllers::JointCommandController controller;
};

TEST_F(TrajectoryController, RejectsSplineThatExceedsOutputLimits)
{
  ASSERT_NO_FATAL_FAILURE(activate("test_overshoot"));
  frame();
  ASSERT_EQ(step(), controller_interface::return_type::ERROR);
  EXPECT_DOUBLE_EQ(output.kp, 0);
}

TEST_F(TrajectoryController, JtcConsumesRepeatedFramesAndStopsOnTimeout)
{
  ASSERT_NO_FATAL_FAILURE(activate("test_jtc"));
  for(int tick = 0; tick < 25; ++tick)
  {
    frame();
    ASSERT_EQ(step(), controller_interface::return_type::OK);
  }
  EXPECT_NEAR(output.position, 0.55, 1e-12);
  EXPECT_NEAR(output.velocity, 1.5, 1e-12);
  EXPECT_DOUBLE_EQ(output.kp, 20.0);
  EXPECT_DOUBLE_EQ(output.kd, 0.5);
  EXPECT_DOUBLE_EQ(output.effort, 1.0);
  for(int tick = 0; tick < 10; ++tick)
  {
    ASSERT_EQ(step(), controller_interface::return_type::OK);
  }
  EXPECT_DOUBLE_EQ(output.kp, 0);
  q = 0.3;
  frame();
  ASSERT_EQ(step(), controller_interface::return_type::OK);
  EXPECT_NEAR(output.position, 0.3003552, 1e-10);
}

TEST_F(TrajectoryController, RuckigSamplesBetweenFrames)
{
  ASSERT_NO_FATAL_FAILURE(activate("test_ruckig"));
  for(int tick = 0; tick < 500; ++tick)
  {
    if(tick % 5 == 0)
    {
      frame();
    }
    ASSERT_EQ(step(), controller_interface::return_type::OK);
    EXPECT_GE(output.position, q);
    EXPECT_LE(output.position, 0.6 + 1e-10);
    EXPECT_LE(std::abs(output.velocity), 1.0);
    if(tick == 0)
    {
      EXPECT_NEAR(output.position, q + 20.0 * std::pow(0.002, 3) / 6, 1e-12);
    }
  }
  EXPECT_DOUBLE_EQ(output.position, 0.6);
  EXPECT_DOUBLE_EQ(output.velocity, 0.0);
}
}  // namespace
