#include <controller_interface/chainable_controller_interface.hpp>
#include <gtest/gtest.h>
#include <hardware_interface/resource_manager.hpp>
#include <lifecycle_msgs/msg/state.hpp>
#include <pluginlib/class_loader.hpp>
#include <robot_motion_hardware/hardware_description.hpp>

#include <array>
#include <chrono>
#include <cmath>
#include <limits>
#include <thread>
#include <unordered_set>

namespace
{
using namespace std::chrono_literals;
namespace hw = hardware_interface;
namespace ci = controller_interface;
using Controller = ci::ChainableControllerInterface;
using State = lifecycle_msgs::msg::State;
using robot_model_interface::RobotModelFactory;

const rclcpp::Duration period(2ms);
const rclcpp::Time start(0, 0, RCL_ROS_TIME);
const robot_config::HardwareConfig mujoco_config{"robot_motion_hardware/MujocoHardware"};

class JointCommandController : public testing::Test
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

  pluginlib::ClassLoader<Controller> loader{ "controller_interface",
                                             "controller_interface::ChainableControllerInterface" };

  std::shared_ptr<Controller> create(const std::string& name)
  {
    auto controller = loader.createSharedInstance("robot_controllers/JointCommandController");
    rclcpp::NodeOptions options;
    options.start_parameter_services(false).start_parameter_event_publisher(false);
    EXPECT_EQ(controller->init(name, "", options), ci::return_type::OK);
    return controller;
  }

  void assign_commands(Controller& controller, hw::ResourceManager& hardware)
  {
    std::vector<hw::LoanedCommandInterface> commands;
    for(const auto& name : controller.command_interface_configuration().names)
    {
      commands.push_back(hardware.claim_command_interface(name));
    }
    std::vector<hw::LoanedStateInterface> states;
    for(const auto& name : controller.state_interface_configuration().names)
    {
      states.push_back(hardware.claim_state_interface(name));
    }
    controller.assign_interfaces(std::move(commands), std::move(states));
  }

  void activate(Controller& controller, hw::ResourceManager& hardware)
  {
    ASSERT_TRUE(controller.set_chained_mode(true));
    assign_commands(controller, hardware);
    ASSERT_EQ(controller.get_node()->activate().id(), State::PRIMARY_STATE_ACTIVE);
  }
};

TEST_F(JointCommandController, G1GroupsPartitionHardwareWithAndWithoutHands)
{
  for(const std::string tool : { "none", "unitree_g1" })
  {
    const auto robot =
        RobotModelFactory::create({ "curobo", "unitree_g1", tool, robot_model_interface::BaseType::kFloating });
    hw::ResourceManager hardware(robot_motion_hardware::generate_hardware_description(*robot, mujoco_config), true, true);
    std::unordered_set<std::string> claimed;
    std::vector<std::shared_ptr<Controller>> groups;
    for(const std::string group :
        { "left_leg", "right_leg", "waist", "left_arm", "right_arm", "left_hand", "right_hand" })
    {
      if(tool == "none" && group.ends_with("hand"))
      {
        continue;
      }
      auto controller = create(group + "_controller");
      EXPECT_FALSE(controller->get_node()->has_parameter("joints"));
      EXPECT_FALSE(controller->get_node()->has_parameter("command_timeout"));
      ASSERT_EQ(controller->configure().id(), State::PRIMARY_STATE_INACTIVE);
      for(const auto& name : controller->command_interface_configuration().names)
      {
        EXPECT_TRUE(claimed.insert(name).second) << name;
      }
      activate(*controller, hardware);
      groups.push_back(controller);
    }
    EXPECT_EQ(claimed.size(), hardware.command_interface_keys().size());
    for(auto& controller : groups)
    {
      EXPECT_EQ(controller->get_node()->deactivate().id(), State::PRIMARY_STATE_INACTIVE);
      controller->release_interfaces();
    }
  }
}

TEST_F(JointCommandController, ChainedFrameDrivesHardwareOnceAndExpires)
{
  const auto robot = RobotModelFactory::create({ "curobo", "unitree_g1" });
  hw::ResourceManager hardware(robot_motion_hardware::generate_hardware_description(*robot, mujoco_config), true, true);
  auto controller = create("left_arm_controller");
  ASSERT_EQ(controller->configure().id(), State::PRIMARY_STATE_INACTIVE);
  auto refs = controller->export_reference_interfaces();
  ASSERT_EQ(refs.size(), 37u);
  hardware.import_controller_reference_interfaces("left_arm_controller", refs);
  activate(*controller, hardware);
  hardware.make_controller_reference_interfaces_available("left_arm_controller");
  std::vector<hw::LoanedCommandInterface> inputs;
  for(const auto& key : controller->command_interface_configuration().names)
  {
    inputs.push_back(hardware.claim_command_interface("left_arm_controller/" + key));
  }
  const auto frame = [&] {
    // Pure feedforward isolates the controller ramp from asynchronous joint motion.
    const std::array values{ 0.2, -0.5, 1.0, 0.0, 0.0 };
    for(std::size_t i = 0; i < inputs.size(); ++i)
    {
      const bool elbow = inputs[i].get_interface_name().starts_with("left_elbow_joint/");
      inputs[i].set_value(elbow ? values[i % values.size()] : 0.0);
    }
  };
  auto effort = hardware.claim_state_interface("left_elbow_joint/effort");
  rclcpp::Time time = start;
  auto expect_effort = [&](double expected) {
    const auto deadline = std::chrono::steady_clock::now() + 1s;
    do
    {
      ASSERT_TRUE(hardware.read(time, period).ok);
      if(std::abs(effort.get_value() - expected) < 1e-10) return;
      std::this_thread::sleep_for(500us);
    } while(std::chrono::steady_clock::now() < deadline);
    FAIL() << "Expected " << expected << ", received " << effort.get_value();
  };
  auto tick = [&](double scale) {
    ASSERT_EQ(controller->update(time, period), ci::return_type::OK);
    ASSERT_TRUE(hardware.write(time, period).ok);
    time += period;
    expect_effort(scale);
  };
  // The first empty controller update leaves hardware in its activation hold.
  ASSERT_EQ(controller->update(time, period), ci::return_type::OK);
  ASSERT_TRUE(hardware.write(time, period).ok);
  time += period;
  frame();
  // At 2 ms per cycle the installed 100 ms ramp and timeout each span 50 ticks.
  for(int i = 1; i <= 50; ++i)
  {
    tick(i / 50.0);
  }
  frame();  // Same values, new command.
  for(int i = 0; i < 50; ++i)
  {
    tick(1.0);
  }
  tick(0.0);
  frame();
  tick(0.02);
  for(auto& input : inputs)
  {
    input.set_value(std::numeric_limits<double>::quiet_NaN());
  }
  EXPECT_EQ(controller->update(time, period), ci::return_type::ERROR);
  tick(0.0);
  frame();
  tick(0.02);
  inputs.front().set_value(0.3);  // Partial batch must never retain the previous gains.
  EXPECT_EQ(controller->update(time, period), ci::return_type::ERROR);
  ASSERT_TRUE(hardware.write(time, period).ok);
  expect_effort(0.0);
  frame();
  inputs.back().set_value(-1.0);
  EXPECT_EQ(controller->update(time, period), ci::return_type::ERROR);
  frame();
  tick(0.02);
  ASSERT_EQ(controller->get_node()->deactivate().id(), State::PRIMARY_STATE_INACTIVE);
  frame();
  ASSERT_EQ(controller->get_node()->activate().id(), State::PRIMARY_STATE_ACTIVE);
  tick(0.0);
  inputs.clear();
  hardware.make_controller_reference_interfaces_unavailable("left_arm_controller");
  hardware.remove_controller_reference_interfaces("left_arm_controller");
  controller->get_node()->deactivate();
  controller->release_interfaces();
}

TEST_F(JointCommandController, RequiresChainedModeBeforeActivation)
{
  const auto robot = RobotModelFactory::create({ "curobo", "unitree_g1" });
  hw::ResourceManager hardware(robot_motion_hardware::generate_hardware_description(*robot, mujoco_config), true, true);
  auto controller = create("left_arm_controller");
  ASSERT_EQ(controller->configure().id(), State::PRIMARY_STATE_INACTIVE);
  assign_commands(*controller, hardware);
  ASSERT_FALSE(controller->is_in_chained_mode());
  EXPECT_EQ(controller->get_node()->activate().id(), State::PRIMARY_STATE_INACTIVE);
  EXPECT_EQ(controller->update(start, period), ci::return_type::ERROR);

  ASSERT_TRUE(controller->set_chained_mode(true));
  ASSERT_EQ(controller->get_node()->activate().id(), State::PRIMARY_STATE_ACTIVE);
  EXPECT_EQ(controller->update(start, period), ci::return_type::OK);
  controller->get_node()->deactivate();
  controller->release_interfaces();
}

TEST_F(JointCommandController, RejectsUnknownInstanceDuringInit)
{
  auto controller = loader.createSharedInstance("robot_controllers/JointCommandController");
  rclcpp::NodeOptions options;
  options.start_parameter_services(false).start_parameter_event_publisher(false);
  EXPECT_EQ(controller->init("unknown_controller", "", options), ci::return_type::ERROR);
}
}  // namespace
