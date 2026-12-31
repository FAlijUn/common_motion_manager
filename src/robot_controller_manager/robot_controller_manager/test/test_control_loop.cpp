#include <robot_controller_manager/robot_controller_manager.hpp>

#include "../src/motion_target_buffer.hpp"
#include "../src/robot_state_buffer.hpp"

#include <gtest/gtest.h>
#include <hardware_interface/system_interface.hpp>
#include <lifecycle_msgs/msg/state.hpp>
#include <rclcpp/utilities.hpp>
#include <robot_config/config_load.hpp>
#include <robot_meta_task/joint_motion.hpp>
#include <robot_meta_task/task_resources.hpp>

#include <algorithm>
#include <array>
#include <chrono>
#include <cstdint>
#include <functional>
#include <limits>
#include <semaphore>
#include <set>
#include <stdexcept>
#include <thread>
#include <vector>

namespace robot_controller_manager
{
namespace
{
struct Sample
{
  rclcpp::Time time;
  rclcpp::Duration period;
};

class TestHardware final : public hardware_interface::SystemInterface
{
public:
  std::vector<hardware_interface::StateInterface> export_state_interfaces() override
  {
    std::vector<hardware_interface::StateInterface> interfaces;
    interfaces.emplace_back(get_name(), "position", &position);
    interfaces.emplace_back(get_name(), "velocity", &velocity);
    if(full_feedback)
    {
      interfaces.emplace_back(get_name(), "effort", &effort);
    }
    return interfaces;
  }
  std::vector<hardware_interface::CommandInterface> export_command_interfaces() override
  {
    std::vector<hardware_interface::CommandInterface> interfaces;
    interfaces.emplace_back(get_name(), "position", &target_position);
    interfaces.emplace_back(get_name(), "velocity", &target_velocity);
    return interfaces;
  }

  hardware_interface::return_type read(const rclcpp::Time& time, const rclcpp::Duration& period) override
  {
    reads.push_back({ time, period });
    if(full_feedback)
    {
      position = static_cast<double>(reads.size());
      velocity = -position;
      effort = 2.0 * position;
    }
    if(throw_on_read)
    {
      throw std::runtime_error("Test hardware read exception");
    }
    if(reads.size() == 1)
    {
      std::this_thread::sleep_for(first_read_delay);
    }
    return reads.size() == fail_read ? hardware_interface::return_type::ERROR : hardware_interface::return_type::OK;
  }

  hardware_interface::return_type write(const rclcpp::Time& time, const rclcpp::Duration& period) override
  {
    writes.push_back({ time, period });
    written_positions.push_back(target_position);
    return writes.size() == fail_write ? hardware_interface::return_type::ERROR : hardware_interface::return_type::OK;
  }

  hardware_interface::CallbackReturn on_error(const rclcpp_lifecycle::State&) override
  {
    ++errors;
    return hardware_interface::CallbackReturn::SUCCESS;
  }

  hardware_interface::CallbackReturn on_deactivate(const rclcpp_lifecycle::State&) override
  {
    ++deactivations;
    return hardware_interface::CallbackReturn::SUCCESS;
  }

  bool full_feedback{};
  double position{}, velocity{}, effort{}, target_position{}, target_velocity{};
  std::chrono::milliseconds first_read_delay{};
  std::size_t fail_read{};
  std::size_t fail_write{};
  bool throw_on_read{};
  std::vector<Sample> reads;
  std::vector<Sample> writes;
  std::vector<double> written_positions;
  int errors{};
  int deactivations{};
};

class FeedbackController final : public controller_interface::ControllerInterface
{
public:
  controller_interface::CallbackReturn on_init() override
  {
    return controller_interface::CallbackReturn::SUCCESS;
  }
  controller_interface::InterfaceConfiguration command_interface_configuration() const override
  {
    return { controller_interface::interface_configuration_type::NONE };
  }
  controller_interface::InterfaceConfiguration state_interface_configuration() const override
  {
    return { controller_interface::interface_configuration_type::ALL };
  }
  controller_interface::return_type update(const rclcpp::Time&, const rclcpp::Duration&) override
  {
    return controller_interface::return_type::OK;
  }
};

class InterfaceProbe final : public controller_interface::ChainableControllerInterface
{
public:
  controller_interface::InterfaceConfiguration commands{ controller_interface::interface_configuration_type::ALL };
  controller_interface::InterfaceConfiguration states{ controller_interface::interface_configuration_type::ALL };
  std::string reference_name{ "target" };
  bool accept_chained_mode{ true };
  int exports{};
  std::function<void()> on_command_configuration;
  std::function<controller_interface::return_type(const rclcpp::Time&, const rclcpp::Duration&)> on_update;

  void write_command(double value)
  {
    command_interfaces_.at(0).set_value(value);
  }

  double reference() const
  {
    return reference_interfaces_.at(0);
  }

  controller_interface::CallbackReturn on_init() override
  {
    return controller_interface::CallbackReturn::SUCCESS;
  }
  controller_interface::InterfaceConfiguration command_interface_configuration() const override
  {
    if(on_command_configuration)
    {
      on_command_configuration();
    }
    return commands;
  }
  controller_interface::InterfaceConfiguration state_interface_configuration() const override
  {
    return states;
  }

  const auto& assigned_commands() const
  {
    return command_interfaces_;
  }
  const auto& assigned_states() const
  {
    return state_interfaces_;
  }

private:
  bool on_set_chained_mode(bool chained) override
  {
    return !chained || accept_chained_mode;
  }
  std::vector<hardware_interface::CommandInterface> on_export_reference_interfaces() override
  {
    ++exports;
    reference_interfaces_.resize(1);
    std::vector<hardware_interface::CommandInterface> references;
    references.emplace_back(get_node()->get_name(), reference_name, &reference_interfaces_.front());
    return references;
  }
  controller_interface::return_type update_reference_from_subscribers() override
  {
    return controller_interface::return_type::ERROR;
  }
  controller_interface::return_type update_and_write_commands(const rclcpp::Time& time,
                                                              const rclcpp::Duration& period) override
  {
    return on_update ? on_update(time, period) : controller_interface::return_type::OK;
  }
};
}  // namespace

class ControlLoopTest : public testing::Test
{
protected:
  void SetUp() override
  {
    rclcpp::init(0, nullptr);
    manager.config_ = { 500.0, 0 };
    manager.resource_manager_ = std::make_unique<hardware_interface::ResourceManager>();
  }

  void TearDown() override
  {
    manager.stop();
    rclcpp::shutdown();
  }

  TestHardware& add_hardware(const std::string& name, bool full_feedback = false)
  {
    auto hardware = std::make_unique<TestHardware>();
    hardware->full_feedback = full_feedback;
    if(full_feedback)
    {
      manager.state_joint_names_.push_back(name);
    }
    auto& result = *hardware;
    hardware_interface::HardwareInfo info{};
    info.name = name;
    info.type = "system";
    manager.resource_manager_->import_component(std::move(hardware), info);
    return result;
  }

  void run_until_failure()
  {
    ASSERT_TRUE(manager.start());
    const auto deadline = std::chrono::steady_clock::now() + std::chrono::seconds(2);
    while(manager.running() && std::chrono::steady_clock::now() < deadline)
    {
      std::this_thread::sleep_for(std::chrono::milliseconds(1));
    }
    const bool timed_out = manager.running();
    manager.stop();
    ASSERT_FALSE(timed_out);
    ASSERT_NE(manager.resource_manager_, nullptr);
  }

  InterfaceProbe& add_probe(const std::string& name)
  {
    auto probe = std::make_shared<InterfaceProbe>();
    EXPECT_EQ(probe->init(name), controller_interface::return_type::OK);
    manager.controllers_.emplace(name, ControllerInfo{ name, "test/InterfaceProbe", probe });
    return *probe;
  }

  const ControllerInfo& info(const std::string& name) const
  {
    return manager.controllers_.at(name);
  }

  void add_feedback_controller()
  {
    auto feedback = std::make_shared<FeedbackController>();
    ASSERT_EQ(feedback->init("feedback"), controller_interface::return_type::OK);
    manager.controllers_.emplace("feedback", ControllerInfo{ "feedback", "test/FeedbackController", feedback });
  }

  void check_claims(bool claimed)
  {
    const auto keys = manager.resource_manager_->available_command_interfaces();
    ASSERT_FALSE(keys.empty());
    for(const auto& key : keys)
    {
      EXPECT_EQ(manager.resource_manager_->command_interface_is_claimed(key), claimed) << key;
    }
  }

  void check_startup_selection()
  {
    const auto config = robot_config::ConfigLoad::load_robot_groups();
    const auto& selected = manager.initial_active_controllers_;
    std::set<std::string> expected;
    for(const auto& [name, group] : config.groups)
    {
      if(group.activate_on_start && manager.controllers_.contains(group.controller))
      {
        expected.insert(group.controller);
      }
    }
    for(const auto& [name, route] : config.passthrough_controllers)
    {
      if(std::any_of(route.controllers.begin(), route.controllers.end(),
                     [&](const auto& target) { return expected.contains(target); }))
      {
        expected.insert(name);
      }
    }
    EXPECT_EQ(selected.size(), expected.size());
    EXPECT_EQ(std::set<std::string>(selected.begin(), selected.end()), expected);
  }

  bool validate_switch(const ControllerSwitchRequest& request, std::string& error) const
  {
    return manager.validate_switch_request(request, error);
  }

  RobotControllerManager::ControllerSwitchPlan switch_plan;

  // Pause after this cycle's switch check so the task can submit before the next read.
  std::binary_semaphore update_entered{ 0 };
  std::binary_semaphore resume_update{ 0 };

  void pause_first_update(InterfaceProbe& probe)
  {
    probe.on_update = [this, first = true](const auto&, const auto&) mutable {
      if(first)
      {
        first = false;
        update_entered.release();
        if(!resume_update.try_acquire_for(std::chrono::seconds(2)))
        {
          return controller_interface::return_type::ERROR;
        }
      }
      return controller_interface::return_type::OK;
    };
  }

  std::optional<ControllerSwitchResult> wait_for_switch(std::uint64_t id)
  {
    const auto deadline = std::chrono::steady_clock::now() + std::chrono::seconds(2);
    while(std::chrono::steady_clock::now() < deadline)
    {
      const auto result = manager.switch_result(id);
      if(!result || result->finished())
      {
        return result;
      }
      std::this_thread::sleep_for(std::chrono::milliseconds(1));
    }
    return std::nullopt;
  }

  bool prepare_switch(const ControllerSwitchRequest& request, std::string& error)
  {
    return manager.prepare_switch_plan(request, switch_plan, error);
  }

  void select_on_start(const std::vector<std::string>& names)
  {
    manager.initial_active_controllers_ = names;
  }

  std::vector<std::string> active_controllers() const
  {
    return controller_names(manager.active_controllers_);
  }

  std::vector<std::string> controller_names(const std::vector<ControllerInfo*>& controllers) const
  {
    std::vector<std::string> names;
    for(const auto* info : controllers)
    {
      EXPECT_EQ(info, &manager.controllers_.at(info->name));
      names.push_back(info->name);
    }
    return names;
  }

  bool stop_requested() const
  {
    return manager.loop_->stop_requested.load();
  }

  void check_controllers(bool hands, std::uint8_t expected_state)
  {
    const auto& controllers = manager.controllers_;
    const auto& selected = manager.initial_active_controllers_;
    const auto names = active_controllers();
    if(manager.running())
    {
      EXPECT_EQ(names, selected);
    }
    else
    {
      EXPECT_TRUE(names.empty());
    }
    const std::set<std::string> active(names.begin(), names.end());
    ASSERT_EQ(controllers.size(), hands ? 10u : 7u);
    EXPECT_EQ(controllers.contains("hands_passthrough_controller"), hands);
    for(const auto* name : { "left_leg_controller", "right_leg_controller", "waist_controller", "left_arm_controller",
                             "right_arm_controller" })
    {
      EXPECT_TRUE(controllers.contains(name)) << name;
    }
    EXPECT_EQ(controllers.contains("left_hand_controller"), hands);
    EXPECT_EQ(controllers.contains("right_hand_controller"), hands);
    for(const auto& [name, entry] : controllers)
    {
      const auto& controller = entry.controller;
      EXPECT_EQ(entry.name, name);
      EXPECT_EQ(name, controller->get_node()->get_name());
      const bool activated = active.contains(name);
      EXPECT_EQ(controller->get_state().id(),
                activated ? lifecycle_msgs::msg::State::PRIMARY_STATE_ACTIVE : expected_state)
          << name;
      if(!entry.forwarded_controllers.empty())
      {
        EXPECT_EQ(entry.plugin, "robot_controllers/PassThroughCommandController");
        EXPECT_FALSE(controller->is_chainable());
        EXPECT_TRUE(entry.state_interfaces.empty());
        std::vector<std::string> expected;
        if(activated)
        {
          for(const auto& target : entry.forwarded_controllers)
          {
            const auto& refs = info(target).reference_interfaces;
            expected.insert(expected.end(), refs.begin(), refs.end());
          }
          for(const auto& key : expected)
          {
            EXPECT_TRUE(resources().command_interface_is_claimed(key)) << key;
          }
        }
        EXPECT_EQ(entry.command_interfaces, expected);
        continue;
      }
      EXPECT_EQ(entry.plugin, "robot_controllers/JointCommandController");
      ASSERT_TRUE(controller->is_chainable());
      const bool configured = expected_state == lifecycle_msgs::msg::State::PRIMARY_STATE_INACTIVE;
      EXPECT_EQ(controller->is_in_chained_mode(), configured);
      if(configured)
      {
        const auto commands = controller->command_interface_configuration().names;
        const auto references = manager.resource_manager_->get_controller_reference_interface_names(name);
        EXPECT_EQ(entry.reference_interfaces, references);
        ASSERT_EQ(references.size(), commands.size() + 2);
        EXPECT_EQ(references[commands.size()], name + "/control_mode");
        EXPECT_EQ(references.back(), name + "/minimum_duration");
        for(std::size_t i = 0; i < commands.size(); ++i)
        {
          EXPECT_EQ(references[i], name + "/" + commands[i]);
          EXPECT_TRUE(manager.resource_manager_->command_interface_exists(references[i]));
          EXPECT_EQ(resources().command_interface_is_available(references[i]), activated);
          EXPECT_EQ(resources().command_interface_is_claimed(commands[i]), activated);
        }
      }
      else
      {
        EXPECT_TRUE(entry.reference_interfaces.empty());
      }
      if(!activated)
      {
        EXPECT_TRUE(entry.command_interfaces.empty());
        EXPECT_TRUE(entry.state_interfaces.empty());
      }
    }
  }

  hardware_interface::ResourceManager& resources()
  {
    return *manager.resource_manager_;
  }

  void prepare_interfaces()
  {
    ASSERT_TRUE(manager.activate_hardware());
    ASSERT_TRUE(manager.configure_controllers());
  }

  bool initialize_simulation()
  {
    robot_config::RobotConfig config{ "moveit", "unitree_g1" };
    config.hardware.plugin = "robot_motion_hardware/MujocoHardware";
    const auto model = robot_model_interface::RobotModelFactory::create(config);
    return manager.initialize(config, *model);
  }

  // Drive individual cycles on the test thread to inspect hardware commands without racing the loop.
  void prepare_targets(robot_meta_task::TaskResources& task)
  {
    ASSERT_TRUE(initialize_simulation());
    ASSERT_NO_FATAL_FAILURE(prepare_interfaces());
    ASSERT_TRUE(register_references());
    manager.connect_motion_targets();
    ASSERT_TRUE(activate_batch(manager.initial_active_controllers_));
    task.connect_motion_targets(manager.motion_targets_);
  }

  bool update_once(double seconds)
  {
    return manager.update(rclcpp::Time(0, 0, RCL_STEADY_TIME), rclcpp::Duration::from_seconds(seconds));
  }

  std::shared_ptr<robot_common::RobotStateReader> bind_state_reader()
  {
    manager.robot_state_ = std::make_shared<RobotStateBuffer>(resources(), manager.state_joint_names_);
    return manager.robot_state_;
  }

  bool read_once()
  {
    return manager.read(rclcpp::Time(0, 0, RCL_STEADY_TIME), rclcpp::Duration::from_seconds(0.002));
  }

  double hardware_command(const std::string& key)
  {
    for(const auto& pair : resources().command_state_pairs())
    {
      if(pair.first.get_name() == key)
      {
        return pair.first.get_value();
      }
    }
    throw std::runtime_error("Missing hardware command " + key);
  }

  auto target_layout() const
  {
    std::vector<robot_common::MotionTarget> targets;
    for(const auto* name : { "waist_controller", "left_arm_controller" })
    {
      for(const auto& target : manager.motion_targets_->layout())
      {
        if(target.controller == name) targets.push_back(target);
      }
    }
    return targets;
  }

  bool activate(const std::string& name)
  {
    return manager.activate_controller(manager.controllers_.at(name));
  }

  bool deactivate(const std::string& name)
  {
    return manager.deactivate_controller(manager.controllers_.at(name));
  }

  bool activate_batch(const std::vector<std::string>& names)
  {
    return manager.activate_controllers(names);
  }

  bool deactivate_batch(const std::vector<std::string>& names)
  {
    return manager.deactivate_controllers(names);
  }

  bool register_references(const std::string& name)
  {
    return manager.register_reference_interfaces(manager.controllers_.at(name));
  }

  bool register_references()
  {
    return manager.register_reference_interfaces();
  }

  bool unregister_references(const std::string& name)
  {
    return manager.unregister_reference_interfaces(manager.controllers_.at(name));
  }

  bool unregister_references()
  {
    return manager.unregister_reference_interfaces();
  }

  bool assign_interfaces(const std::string& name)
  {
    return manager.assign_interfaces(manager.controllers_.at(name));
  }

  bool assign_interfaces()
  {
    return manager.assign_interfaces();
  }

  void release_interfaces(const std::string& name)
  {
    manager.release_interfaces(manager.controllers_.at(name));
  }

  controller_interface::ControllerInterfaceBase& controller(const std::string& name)
  {
    return *info(name).controller;
  }

  void check_hardware_inactive()
  {
    const auto components = manager.resource_manager_->get_components_status();
    EXPECT_EQ(components.at("MujocoHardware").state.id(), lifecycle_msgs::msg::State::PRIMARY_STATE_INACTIVE);
  }

  void check_initialization_rolled_back()
  {
    EXPECT_TRUE(manager.controllers_.empty());
    EXPECT_TRUE(manager.initial_active_controllers_.empty());
    EXPECT_EQ(manager.resource_manager_, nullptr);
    EXPECT_FALSE(manager.start());
  }

  RobotControllerManager manager;
};

TEST_F(ControlLoopTest, SuccessfulReadsPublishOnlyTheLatestCompleteFeedback)
{
  auto& drive = add_hardware("drive", true);
  drive.fail_read = 4;
  ASSERT_NO_FATAL_FAILURE(prepare_interfaces());
  auto reader = bind_state_reader();
  auto state = reader->make_state();
  EXPECT_FALSE(reader->try_read(state));
  const auto start = std::chrono::steady_clock::now();
  ASSERT_TRUE(read_once());
  ASSERT_TRUE(read_once());
  ASSERT_TRUE(read_once());
  ASSERT_TRUE(reader->try_read(state));
  EXPECT_EQ(state.sequence, 3u);
  EXPECT_GE(state.stamp, start);
  EXPECT_LE(state.stamp, std::chrono::steady_clock::now());
  EXPECT_DOUBLE_EQ(state.joints.position[0], 3.0);
  EXPECT_DOUBLE_EQ(state.joints.velocity[0], -3.0);
  EXPECT_DOUBLE_EQ(state.joints.effort[0], 6.0);
  EXPECT_FALSE(reader->try_read(state));
  ASSERT_FALSE(read_once());
  EXPECT_FALSE(reader->try_read(state));
  EXPECT_EQ(state.sequence, 3u);
}

TEST_F(ControlLoopTest, TaskResourcesRefreshOnDemandAndRetainTheLastValidSnapshot)
{
  add_hardware("drive", true);
  ASSERT_NO_FATAL_FAILURE(prepare_interfaces());
  robot_meta_task::TaskResources task;
  EXPECT_EQ(task.read_state(), nullptr);
  EXPECT_THROW(task.joint_index("drive"), std::logic_error);
  auto reader = bind_state_reader();
  task.connect_robot_state(reader);
  const auto drive = task.joint_index("drive");
  EXPECT_THROW(task.joint_index("missing"), std::out_of_range);
  EXPECT_EQ(task.read_state(), nullptr);

  ASSERT_TRUE(read_once());
  const auto* first = task.read_state();
  ASSERT_NE(first, nullptr);
  const auto stamp = first->stamp;
  const auto* storage = first->joints.position.data();
  const auto* cached = task.read_state();
  ASSERT_EQ(cached, first);
  EXPECT_EQ(cached->sequence, 1u);
  EXPECT_EQ(cached->stamp, stamp);
  EXPECT_DOUBLE_EQ(cached->joints.position.at(drive), 1.0);

  ASSERT_TRUE(read_once());
  ASSERT_TRUE(read_once());
  EXPECT_EQ(first->sequence, 1u);
  const auto* latest = task.read_state();
  ASSERT_NE(latest, nullptr);
  EXPECT_EQ(latest->joints.position.data(), storage);
  EXPECT_EQ(latest->sequence, 3u);
  EXPECT_DOUBLE_EQ(latest->joints.position.at(drive), 3.0);

  task.connect_robot_state(bind_state_reader());
  EXPECT_EQ(task.read_state(), nullptr);
  ASSERT_TRUE(read_once());
  ASSERT_NE(task.read_state(), nullptr);
  task.connect_robot_state(nullptr);
  EXPECT_EQ(task.read_state(), nullptr);
}

TEST_F(ControlLoopTest, TaskThreadReceivesConsistentSnapshotsWithoutActiveControllers)
{
  add_hardware("drive", true);
  EXPECT_FALSE(manager.robot_state());
  ASSERT_TRUE(manager.start());
  auto reader = manager.robot_state();
  ASSERT_TRUE(reader);
  ASSERT_EQ(reader->joint_names(), std::vector<std::string>{ "drive" });
  auto state = reader->make_state();
  const auto deadline = std::chrono::steady_clock::now() + std::chrono::seconds(2);
  std::uint64_t last = 0;
  int received = 0;
  while(received < 10 && std::chrono::steady_clock::now() < deadline)
  {
    if(reader->try_read(state))
    {
      EXPECT_GT(state.sequence, last);
      last = state.sequence;
      const double sample = static_cast<double>(state.sequence);
      EXPECT_DOUBLE_EQ(state.joints.position[0], sample);
      EXPECT_DOUBLE_EQ(state.joints.velocity[0], -sample);
      EXPECT_DOUBLE_EQ(state.joints.effort[0], 2.0 * sample);
      ++received;
    }
    std::this_thread::sleep_for(std::chrono::milliseconds(1));
  }
  EXPECT_EQ(received, 10);
  manager.stop();
  EXPECT_FALSE(manager.robot_state());
  EXPECT_FALSE(reader->try_read(state));
  ASSERT_TRUE(manager.start());
  EXPECT_NE(reader, manager.robot_state());
  EXPECT_FALSE(reader->try_read(state));
}

TEST_F(ControlLoopTest, StateBufferBindsInModelOrderAndClosesWithUnreadFeedback)
{
  auto& a = add_hardware("a", true);
  auto& b = add_hardware("b", true);
  add_hardware("incomplete");
  ASSERT_NO_FATAL_FAILURE(prepare_interfaces());
  EXPECT_THROW(RobotStateBuffer(resources(), { "a", "incomplete" }), std::runtime_error);
  RobotStateBuffer buffer(resources(), { "b", "a" });
  a.position = 1.5;
  b.position = -0.5;
  buffer.publish();
  auto state = buffer.make_state();
  EXPECT_EQ(state.joints.name, (std::vector<std::string>{ "b", "a" }));
  ASSERT_TRUE(buffer.try_read(state));
  EXPECT_DOUBLE_EQ(state.joints.position[0], -0.5);
  EXPECT_DOUBLE_EQ(state.joints.position[1], 1.5);
  buffer.publish();
  buffer.close();
  EXPECT_FALSE(buffer.try_read(state));
  EXPECT_EQ(state.sequence, 1u);
}

TEST_F(ControlLoopTest, JointMotionUsesBothTaskChannelsAndWaitsForHostPublication)
{
  robot_meta_task::TaskResources task;
  ASSERT_NO_FATAL_FAILURE(prepare_targets(task));
  task.connect_robot_state(bind_state_reader());
  robot_meta_task::JointGroupTarget waist{ "waist_controller",
                                          { { "waist_yaw_joint" }, { "waist_roll_joint" }, { "waist_pitch_joint" } } };
  robot_meta_task::JointMotion motion(task, waist);
  ASSERT_TRUE(read_once());
  motion.capture_positions(waist.joints);
  const auto* state = task.read_state();
  ASSERT_NE(state, nullptr);
  for(const auto& target : waist.joints)
  {
    EXPECT_DOUBLE_EQ(target.position, state->joints.position.at(task.joint_index(target.joint)));
  }
  waist.joints[0].position = 0.2;
  motion.command(waist.joints);
  ASSERT_TRUE(update_once(0.002));
  EXPECT_DOUBLE_EQ(hardware_command("waist_yaw_joint/position"), 0.0);
  ASSERT_TRUE(task.publish());
  ASSERT_TRUE(update_once(0.002));
  EXPECT_DOUBLE_EQ(hardware_command("waist_yaw_joint/position"), 0.2);
  motion.clear();
  ASSERT_TRUE(task.publish());
  ASSERT_TRUE(update_once(0.002));
  EXPECT_DOUBLE_EQ(hardware_command("waist_yaw_joint/position"), 0.0);
}

TEST_F(ControlLoopTest, TaskTargetsReachJointControllersInOneCycleAndExpireWithoutReplay)
{
  robot_meta_task::TaskResources task;
  ASSERT_NO_FATAL_FAILURE(prepare_targets(task));
  auto targets = target_layout();
  ASSERT_EQ(targets.size(), 2u);
  ASSERT_EQ(targets[0].controller, "waist_controller");
  ASSERT_EQ(targets[1].controller, "left_arm_controller");
  targets[0].joints.at(0).position = 0.1;
  task.add_motion_target(targets[0]);
  ASSERT_TRUE(task.publish());
  targets[0].joints[0].position = 0.2;
  targets[0].joints[0].velocity = -0.3;
  targets[1].joints.at(0).position = -0.4;
  task.add_motion_target(targets[1]);
  task.add_motion_target(targets[0]);
  ASSERT_TRUE(task.publish());
  EXPECT_FALSE(task.publish());
  ASSERT_TRUE(update_once(0.002));
  EXPECT_DOUBLE_EQ(hardware_command("waist_yaw_joint/position"), 0.2);
  EXPECT_DOUBLE_EQ(hardware_command("waist_yaw_joint/velocity"), -0.3);
  EXPECT_DOUBLE_EQ(hardware_command("left_shoulder_pitch_joint/position"), -0.4);

  // A canceled tick must not refresh the waist when the next tick only commands the arm.
  task.add_motion_target(targets[0]);
  task.clear_motion_targets();
  task.add_motion_target(targets[1]);
  ASSERT_TRUE(task.publish());
  ASSERT_TRUE(update_once(info("waist_controller").command_timeout + 0.001));
  EXPECT_DOUBLE_EQ(hardware_command("waist_yaw_joint/position"), 0.0);
  EXPECT_DOUBLE_EQ(hardware_command("left_shoulder_pitch_joint/position"), -0.4);
}

TEST_F(ControlLoopTest, MalformedTargetsDoNotReplacePendingCommands)
{
  robot_meta_task::TaskResources task;
  ASSERT_NO_FATAL_FAILURE(prepare_targets(task));
  auto targets = target_layout();
  const auto publish = [&] {
    for(const auto& target : targets)
    {
      task.add_motion_target(target);
    }
    return task.publish();
  };
  targets.at(0).joints.at(0).position = 0.2;
  ASSERT_TRUE(publish());
  targets[0].joints[0].position = -0.1;
  targets[0].minimum_duration = -1;
  EXPECT_FALSE(publish());
  targets[0].minimum_duration = 0;
  targets[0].control_mode = robot_common::ControlMode::kJtc;
  EXPECT_FALSE(publish());  // Neither a per-frame duration nor a configured JTC duration.
  targets[0].control_mode = static_cast<robot_common::ControlMode>(55);
  EXPECT_FALSE(publish());
  targets[0].control_mode.reset();
  EXPECT_FALSE(task.publish());
  task.add_motion_target(targets[0]);
  task.add_motion_target(targets[0]);
  EXPECT_FALSE(task.publish());
  auto& arm = targets.at(1);
  arm.controller = "right_arm_controller";
  EXPECT_FALSE(publish());
  arm.controller = "left_arm_controller";
  arm.joints.at(0).kp = -1.0;
  EXPECT_FALSE(publish());
  arm.joints[0].kp = std::numeric_limits<double>::quiet_NaN();
  EXPECT_FALSE(publish());
  arm.joints[0].kp = 0.0;
  std::swap(arm.joints[0], arm.joints.at(1));
  EXPECT_FALSE(publish());
  arm.joints.pop_back();
  EXPECT_FALSE(publish());
  ASSERT_TRUE(update_once(0.002));
  EXPECT_DOUBLE_EQ(hardware_command("waist_yaw_joint/position"), 0.2);
}

TEST_F(ControlLoopTest, TaskPublisherIsScopedToOneControlRun)
{
  robot_meta_task::TaskResources task;
  ASSERT_TRUE(initialize_simulation());
  select_on_start({ "left_leg_controller", "right_leg_controller", "waist_controller",
                    "lower_body_passthrough_controller" });
  EXPECT_FALSE(manager.motion_targets());
  ASSERT_TRUE(manager.start());
  auto publisher = manager.motion_targets();
  ASSERT_TRUE(publisher);
  auto targets = publisher->layout();
  ASSERT_EQ(targets.size(), 3u);
  EXPECT_EQ(targets.front().controller, "left_leg_controller");
  task.add_motion_target(targets.front());
  EXPECT_FALSE(task.publish());
  task.connect_motion_targets(publisher);
  task.add_motion_target(targets.front());
  ASSERT_TRUE(task.publish());
  manager.stop();
  check_claims(false);
  EXPECT_FALSE(manager.motion_targets());
  task.add_motion_target(targets.front());
  EXPECT_FALSE(task.publish());
  ASSERT_TRUE(manager.start());
  task.add_motion_target(targets.front());
  EXPECT_FALSE(task.publish());
  task.add_motion_target(targets.front());
  task.connect_motion_targets(manager.motion_targets());
  EXPECT_FALSE(task.publish());
  task.add_motion_target(targets.front());
  EXPECT_TRUE(task.publish());
}

TEST_F(ControlLoopTest, TargetBufferSharesOnlyFreshCompleteSnapshotsWithoutClaimingReferences)
{
  ControllerInfo arm{ "arm", "test" };
  ControllerInfo leg{ "leg", "test" };
  arm.target_joints = leg.target_joints = { "joint" };
  arm.command_timeout = 1.0;
  arm.supports_ruckig = true;
  leg.command_timeout = 0.001;
  MotionTargetBuffer buffer({ &arm, &leg });
  auto targets = buffer.layout();
  ASSERT_EQ(targets.size(), 2u);
  targets[0].joints.at(0) = { "joint", 0.2, -0.3, 0.4, 5.0, 0.6 };
  targets[0].control_mode = robot_common::ControlMode::kRuckig;
  targets[0].minimum_duration = 2.5;
  targets[1].joints.at(0).position = 0.1;
  ASSERT_TRUE(buffer.publish(targets));
  std::this_thread::sleep_for(std::chrono::milliseconds(3));
  buffer.acquire_pending();
  EXPECT_EQ(buffer.current_target(0), nullptr);
  EXPECT_EQ(buffer.current_target(1), nullptr);
  ASSERT_TRUE(buffer.publish({ targets[0] }));
  buffer.acquire_pending();
  const auto* first = buffer.current_target(0);
  ASSERT_NE(first, nullptr);
  EXPECT_EQ(first->control_mode, robot_common::ControlMode::kRuckig);
  EXPECT_DOUBLE_EQ(first->minimum_duration, 2.5);
  EXPECT_EQ(buffer.current_target(1), nullptr);
  targets[0].control_mode = robot_common::ControlMode::kJtc;
  ASSERT_TRUE(buffer.publish({ targets[0] }));
  EXPECT_EQ(buffer.current_target(0), first);
  EXPECT_EQ(first->control_mode, robot_common::ControlMode::kRuckig);
  buffer.acquire_pending();
  ASSERT_NE(buffer.current_target(0), nullptr);
  EXPECT_EQ(buffer.current_target(0)->control_mode, robot_common::ControlMode::kJtc);
  buffer.acquire_pending();
  EXPECT_EQ(buffer.current_target(0), nullptr);
  buffer.close();
  EXPECT_FALSE(buffer.publish(targets));
}

TEST_F(ControlLoopTest, PassThroughForwardsEveryFieldAndLeavesOmittedModeUntouched)
{
  pluginlib::ClassLoader<controller_interface::ControllerInterface> loader(
      "controller_interface", "controller_interface::ControllerInterface");
  auto plugin = loader.createSharedInstance("robot_controllers/PassThroughCommandController");
  ASSERT_EQ(plugin->init("test_passthrough"), controller_interface::return_type::OK);
  ASSERT_EQ(plugin->configure().id(), lifecycle_msgs::msg::State::PRIMARY_STATE_INACTIVE);
  ControllerInfo arm{ "arm", "test" };
  arm.target_joints = { "joint" };
  arm.command_timeout = 1.0;
  arm.supports_ruckig = true;
  auto buffer = std::make_shared<MotionTargetBuffer>(std::vector<ControllerInfo*>{ &arm });
  auto& consumer = dynamic_cast<robot_common::MotionTargetConsumer&>(*plugin);
  consumer.connect_motion_targets(buffer, { "arm" });

  std::array<double, 7> values{};
  std::vector<hardware_interface::CommandInterface> refs;
  for(const auto* field : { "joint/position", "joint/velocity", "joint/effort", "joint/kp", "joint/kd",
                            "control_mode", "minimum_duration" })
  {
    refs.emplace_back("arm", field, &values.at(refs.size()));
  }
  std::vector<hardware_interface::LoanedCommandInterface> loans;
  for(auto& ref : refs)
  {
    loans.emplace_back(ref);
  }
  plugin->assign_interfaces(std::move(loans), {});
  ASSERT_EQ(plugin->get_node()->activate().id(), lifecycle_msgs::msg::State::PRIMARY_STATE_ACTIVE);
  auto targets = buffer->layout();
  auto& target = targets.front();
  target.joints.at(0) = { "joint", 0.2, -0.3, 0.4, 5.0, 0.6 };
  target.control_mode = robot_common::ControlMode::kRuckig;
  target.minimum_duration = 2.5;
  const auto step = [&] {
    buffer->acquire_pending();
    return plugin->update(rclcpp::Time(0), rclcpp::Duration::from_seconds(0.002));
  };
  ASSERT_TRUE(buffer->publish(targets));
  ASSERT_EQ(step(), controller_interface::return_type::OK);
  EXPECT_EQ(values, (std::array<double, 7>{ 0.2, -0.3, 0.4, 5.0, 0.6, 1.0, 2.5 }));
  values.fill(-1.0);
  ASSERT_EQ(step(), controller_interface::return_type::OK);
  EXPECT_TRUE(std::all_of(values.begin(), values.end(), [](double value) { return value == -1.0; }));
  target.control_mode.reset();
  ASSERT_TRUE(buffer->publish(targets));
  ASSERT_EQ(step(), controller_interface::return_type::OK);
  EXPECT_DOUBLE_EQ(values[5], -1.0);
  target.control_mode = robot_common::ControlMode::kJtc;
  ASSERT_TRUE(buffer->publish(targets));
  ASSERT_EQ(step(), controller_interface::return_type::OK);
  EXPECT_DOUBLE_EQ(values[5], 2.0);
  EXPECT_DOUBLE_EQ(values[6], 2.5);
  ASSERT_EQ(plugin->get_node()->deactivate().id(), lifecycle_msgs::msg::State::PRIMARY_STATE_INACTIVE);
  plugin->release_interfaces();
}

TEST_F(ControlLoopTest, PassThroughOwnsOnlyItsDownstreamReferencesAndReleasesThemTogether)
{
  robot_meta_task::TaskResources task;
  ASSERT_NO_FATAL_FAILURE(prepare_targets(task));
  const std::string lower = "lower_body_passthrough_controller";
  const std::string upper = "upper_body_passthrough_controller";
  EXPECT_FALSE(deactivate("waist_controller"));
  ASSERT_TRUE(deactivate(lower));
  for(const auto& name : info(lower).forwarded_controllers)
  {
    for(const auto& key : info(name).reference_interfaces)
    {
      EXPECT_FALSE(resources().command_interface_is_claimed(key));
    }
  }
  for(const auto& key : info(upper).command_interfaces)
  {
    EXPECT_TRUE(resources().command_interface_is_claimed(key));
  }
  {
    auto loan = resources().claim_command_interface("waist_controller/waist_yaw_joint/kd");
    EXPECT_FALSE(activate(lower));
    EXPECT_FALSE(resources().command_interface_is_claimed("left_leg_controller/left_hip_pitch_joint/position"));
    EXPECT_TRUE(info(lower).command_interfaces.empty());
  }
  ASSERT_TRUE(activate(lower));
  EXPECT_TRUE(resources().command_interface_is_claimed("waist_controller/waist_yaw_joint/kd"));
}

TEST_F(ControlLoopTest, JointControllerWithoutPassThroughDoesNotExposeTaskTargets)
{
  ASSERT_TRUE(initialize_simulation());
  select_on_start({ "waist_controller" });
  ASSERT_TRUE(manager.start());
  EXPECT_TRUE(manager.motion_targets()->layout().empty());
  EXPECT_FALSE(resources().command_interface_is_claimed("waist_controller/waist_yaw_joint/position"));
  manager.stop();
}

TEST_F(ControlLoopTest, ConfiguresOnlyAssembledControllerGroupsOnStart)
{
  robot_config::RobotConfig config{ "moveit", "unitree_g1" };
  config.hardware.plugin = "robot_motion_hardware/MujocoHardware";
  for(const std::string tool : { "none", "unitree_g1", "unitree_g1_rubber" })
  {
    SCOPED_TRACE(tool);
    config.end_effector = tool;
    const auto model = robot_model_interface::RobotModelFactory::create(config);
    ASSERT_TRUE(manager.initialize(config, *model));
    check_startup_selection();
    check_controllers(tool == "unitree_g1", lifecycle_msgs::msg::State::PRIMARY_STATE_UNCONFIGURED);
    ASSERT_TRUE(manager.start());
    ASSERT_TRUE(manager.running());
    check_controllers(tool == "unitree_g1", lifecycle_msgs::msg::State::PRIMARY_STATE_INACTIVE);
    auto reader = manager.robot_state();
    ASSERT_TRUE(reader);
    EXPECT_EQ(reader->joint_names(), model->actuated_joint_names());
    ASSERT_EQ(reader->joint_names().size(), tool == "unitree_g1" ? 43u : 29u);
    auto state = reader->make_state();
    const auto deadline = std::chrono::steady_clock::now() + std::chrono::seconds(2);
    while(!reader->try_read(state) && std::chrono::steady_clock::now() < deadline)
    {
      std::this_thread::sleep_for(std::chrono::milliseconds(1));
    }
    EXPECT_GT(state.sequence, 0u);
    EXPECT_TRUE(state.valid_joint(reader->joint_index("waist_yaw_joint")));
    manager.stop();
    EXPECT_FALSE(reader->try_read(state));
    check_claims(false);
    check_controllers(tool == "unitree_g1", lifecycle_msgs::msg::State::PRIMARY_STATE_INACTIVE);
  }
}

TEST_F(ControlLoopTest, ValidatesSwitchNamesOnSubmissionWithoutChangingTheActiveControllers)
{
  add_hardware("drive");
  add_probe("writer");
  add_probe("standby");
  select_on_start({ "writer" });
  ASSERT_TRUE(manager.start());

  const auto reject = [&](const ControllerSwitchRequest& request, const std::string& reason) {
    const auto result = manager.switch_controllers(request);
    EXPECT_EQ(result.status, ControllerSwitchStatus::kFailed);
    EXPECT_EQ(result.request_id, 0u);
    EXPECT_NE(result.message.find(reason), std::string::npos) << result.message;
  };
  reject({}, "empty");
  reject({ { "" }, {} }, "name cannot be empty");
  reject({ { "missing" }, {} }, "Unknown controller 'missing'");
  reject({ { "standby" }, { "missing" } }, "Unknown controller 'missing'");
  reject({ { "standby", "standby" }, {} }, "Duplicate controller 'standby' in activate");
  reject({ {}, { "writer", "writer" } }, "Duplicate controller 'writer' in deactivate");
  reject({ { "standby", "writer" }, { "writer" } }, "'writer' appears in both");
  reject({ { "standby" }, {} }, "drive/position");

  EXPECT_EQ(active_controllers(), std::vector<std::string>{ "writer" });
  EXPECT_TRUE(resources().command_interface_is_claimed("drive/position"));
  EXPECT_FALSE(info("standby").has_assigned_interfaces());
  EXPECT_TRUE(manager.running());
}

TEST_F(ControlLoopTest, SwitchSlotRejectsOverwriteAndRetainsOnlyTheLastAcceptedResult)
{
  add_hardware("drive");
  pause_first_update(add_probe("writer"));
  add_probe("standby");
  select_on_start({ "writer" });
  ASSERT_TRUE(manager.start());
  ASSERT_TRUE(update_entered.try_acquire_for(std::chrono::seconds(2)));

  const ControllerSwitchRequest satisfied{ { "writer" }, { "standby" } };
  const auto first = manager.switch_controllers(satisfied);
  const auto busy = manager.switch_controllers({ { "standby" }, { "writer" } });
  const auto pending = manager.switch_result(first.request_id);
  resume_update.release();
  ASSERT_NE(first.request_id, 0u);
  EXPECT_EQ(busy.request_id, 0u);
  EXPECT_NE(busy.message.find("in progress"), std::string::npos);
  ASSERT_TRUE(pending);
  EXPECT_EQ(pending->status, ControllerSwitchStatus::kPending);
  const auto done = wait_for_switch(first.request_id);
  ASSERT_TRUE(done);
  EXPECT_EQ(done->status, ControllerSwitchStatus::kSucceeded);
  EXPECT_EQ(done->request_id, first.request_id);
  EXPECT_EQ(manager.switch_controllers({}).request_id, 0u);
  EXPECT_TRUE(manager.switch_result(first.request_id));
  EXPECT_FALSE(manager.switch_result(0));

  const auto second = manager.switch_controllers({ { "standby" }, { "writer" } });
  ASSERT_GT(second.request_id, first.request_id);
  EXPECT_FALSE(manager.switch_result(first.request_id));
  const auto switched = wait_for_switch(second.request_id);
  ASSERT_TRUE(switched);
  EXPECT_EQ(switched->status, ControllerSwitchStatus::kSucceeded);
  EXPECT_EQ(active_controllers(), std::vector<std::string>{ "standby" });
  EXPECT_FALSE(info("writer").has_assigned_interfaces());
  EXPECT_TRUE(info("standby").has_assigned_interfaces());
}

TEST_F(ControlLoopTest, RuntimeSwitchUpdatesNewChainInTheHandoffCycleWithoutResolvingInterfacesAgain)
{
  auto& drive = add_hardware("drive");
  auto& motor = add_probe("motor");
  auto& old = add_probe("old");
  auto& arm = add_probe("arm");
  auto& planner = add_probe("planner");
  motor.commands = { controller_interface::interface_configuration_type::INDIVIDUAL, { "drive/position" } };
  old.commands = { controller_interface::interface_configuration_type::INDIVIDUAL, { "motor/target" } };
  arm.commands = old.commands;
  planner.commands = { controller_interface::interface_configuration_type::INDIVIDUAL, { "arm/target" } };
  select_on_start({ "motor", "old" });
  pause_first_update(old);
  motor.on_update = [&](const auto&, const auto&) {
    motor.write_command(motor.reference() + 1.0);
    if(drive.reads.size() == 2)
    {
      update_entered.release();
    }
    return controller_interface::return_type::OK;
  };
  arm.on_update = [&](const auto&, const auto&) {
    arm.write_command(arm.reference() * 2.0);
    return controller_interface::return_type::OK;
  };
  planner.on_update = [&](const auto&, const auto&) {
    planner.write_command(3.0);
    return controller_interface::return_type::OK;
  };
  ASSERT_TRUE(manager.start());
  ASSERT_TRUE(update_entered.try_acquire_for(std::chrono::seconds(2)));
  int lookups = 0;
  arm.on_command_configuration = [&] { ++lookups; };
  const auto request = manager.switch_controllers({ { "planner", "arm" }, { "old" } });
  resume_update.release();
  ASSERT_NE(request.request_id, 0u) << request.message;
  ASSERT_TRUE(update_entered.try_acquire_for(std::chrono::seconds(2)));
  const auto result = manager.switch_result(request.request_id);
  manager.stop();
  ASSERT_TRUE(result);
  EXPECT_EQ(result->status, ControllerSwitchStatus::kSucceeded);
  EXPECT_EQ(lookups, 1);
  ASSERT_GE(drive.written_positions.size(), 2u);
  EXPECT_DOUBLE_EQ(drive.written_positions[1], 7.0);
}

TEST_F(ControlLoopTest, RuntimeSwitchRestoresOldChainAndOrderAfterPartialActivation)
{
  add_hardware("drive");
  add_probe("motor");
  auto& old = add_probe("old");
  old.commands = { controller_interface::interface_configuration_type::INDIVIDUAL, { "motor/target" } };
  add_probe("peer").commands = { controller_interface::interface_configuration_type::NONE };
  auto& replacement = add_probe("replacement");
  replacement.commands = { controller_interface::interface_configuration_type::INDIVIDUAL, { "drive/position" } };
  auto& failing = add_probe("failing");
  failing.commands = { controller_interface::interface_configuration_type::INDIVIDUAL, { "replacement/target" } };
  failing.get_node()->register_on_activate(
      [](const rclcpp_lifecycle::State&) { return controller_interface::CallbackReturn::FAILURE; });
  const std::vector<std::string> original{ "motor", "old", "peer" };
  select_on_start(original);
  ASSERT_TRUE(manager.start());
  const auto loans = info("motor").command_interfaces;
  const auto request = manager.switch_controllers({ { "failing", "replacement" }, { "motor", "old" } });
  ASSERT_NE(request.request_id, 0u) << request.message;
  const auto result = wait_for_switch(request.request_id);
  ASSERT_TRUE(result);
  EXPECT_EQ(result->status, ControllerSwitchStatus::kFailed);
  EXPECT_NE(result->message.find("activation failed"), std::string::npos);
  EXPECT_TRUE(manager.running());
  EXPECT_EQ(active_controllers(), original);
  EXPECT_EQ(info("motor").command_interfaces, loans);
  EXPECT_TRUE(resources().command_interface_is_claimed("motor/target"));
  EXPECT_FALSE(resources().command_interface_is_available("replacement/target"));
  EXPECT_FALSE(info("replacement").has_assigned_interfaces());
  EXPECT_FALSE(info("failing").has_assigned_interfaces());

  const auto retry = manager.switch_controllers({ { "replacement" }, { "motor", "old" } });
  ASSERT_NE(retry.request_id, 0u) << retry.message;
  const auto done = wait_for_switch(retry.request_id);
  ASSERT_TRUE(done);
  EXPECT_EQ(done->status, ControllerSwitchStatus::kSucceeded);
  EXPECT_EQ(active_controllers(), (std::vector<std::string>{ "peer", "replacement" }));
}

TEST_F(ControlLoopTest, RuntimeSwitchReturnsPartialLoansWhenAnExternalClaimWinsAfterValidation)
{
  add_hardware("drive");
  auto& old = add_probe("old");
  old.commands = { controller_interface::interface_configuration_type::INDIVIDUAL, { "drive/position" } };
  pause_first_update(old);
  add_probe("replacement").commands = { controller_interface::interface_configuration_type::INDIVIDUAL,
                                        { "drive/position", "drive/velocity" } };
  select_on_start({ "old" });
  ASSERT_TRUE(manager.start());
  ASSERT_TRUE(update_entered.try_acquire_for(std::chrono::seconds(2)));
  const auto request = manager.switch_controllers({ { "replacement" }, { "old" } });
  auto external = resources().claim_command_interface("drive/velocity");
  resume_update.release();
  ASSERT_NE(request.request_id, 0u) << request.message;
  const auto result = wait_for_switch(request.request_id);
  ASSERT_TRUE(result);
  EXPECT_EQ(result->status, ControllerSwitchStatus::kFailed);
  EXPECT_TRUE(manager.running());
  EXPECT_EQ(active_controllers(), std::vector<std::string>{ "old" });
  EXPECT_EQ(info("old").command_interfaces, std::vector<std::string>{ "drive/position" });
  EXPECT_FALSE(info("replacement").has_assigned_interfaces());
  EXPECT_TRUE(resources().command_interface_is_claimed("drive/velocity"));
  EXPECT_TRUE(resources().command_interface_is_claimed("drive/position"));
}

TEST_F(ControlLoopTest, RuntimeSwitchRestoresConsumerWhenProviderRejectsDeactivation)
{
  add_hardware("drive");
  auto& motor = add_probe("motor");
  motor.get_node()->register_on_deactivate([first = true](const rclcpp_lifecycle::State&) mutable {
    if(first)
    {
      first = false;
      return controller_interface::CallbackReturn::FAILURE;
    }
    return controller_interface::CallbackReturn::SUCCESS;
  });
  add_probe("arm").commands = { controller_interface::interface_configuration_type::INDIVIDUAL, { "motor/target" } };
  select_on_start({ "motor", "arm" });
  ASSERT_TRUE(manager.start());
  const auto request = manager.switch_controllers({ {}, { "motor", "arm" } });
  ASSERT_NE(request.request_id, 0u) << request.message;
  const auto result = wait_for_switch(request.request_id);
  ASSERT_TRUE(result);
  EXPECT_EQ(result->status, ControllerSwitchStatus::kFailed);
  EXPECT_NE(result->message.find("deactivation failed"), std::string::npos);
  EXPECT_EQ(active_controllers(), (std::vector<std::string>{ "motor", "arm" }));
  EXPECT_TRUE(resources().command_interface_is_claimed("motor/target"));
  EXPECT_TRUE(manager.running());
}

TEST_F(ControlLoopTest, RuntimeSwitchStopsBeforeWriteIfPreviousWriterCannotBeRestored)
{
  auto& drive = add_hardware("drive");
  auto& writer = add_probe("writer");
  pause_first_update(writer);
  auto& replacement = add_probe("replacement");
  const auto reject = [](const rclcpp_lifecycle::State&) { return controller_interface::CallbackReturn::FAILURE; };
  replacement.get_node()->register_on_activate(reject);
  select_on_start({ "writer" });
  ASSERT_TRUE(manager.start());
  ASSERT_TRUE(update_entered.try_acquire_for(std::chrono::seconds(2)));
  writer.get_node()->register_on_activate(reject);
  const auto request = manager.switch_controllers({ { "replacement" }, { "writer" } });
  resume_update.release();
  ASSERT_NE(request.request_id, 0u) << request.message;
  const auto result = wait_for_switch(request.request_id);
  manager.stop();
  ASSERT_TRUE(result);
  EXPECT_EQ(result->status, ControllerSwitchStatus::kFailed);
  EXPECT_NE(result->message.find("stopping"), std::string::npos);
  EXPECT_EQ(drive.reads.size(), 2u);
  EXPECT_EQ(drive.writes.size(), 1u);
  EXPECT_TRUE(active_controllers().empty());
  check_claims(false);
}

TEST_F(ControlLoopTest, HardwareFaultWaitsForSwitchPreparationBeforeTearingDownControllers)
{
  auto& drive = add_hardware("drive");
  drive.fail_read = 2;
  pause_first_update(add_probe("writer"));
  auto& standby = add_probe("standby");
  select_on_start({ "writer" });
  ASSERT_TRUE(manager.start());
  ASSERT_TRUE(update_entered.try_acquire_for(std::chrono::seconds(2)));

  bool inspected = false;
  standby.on_command_configuration = [&] {
    inspected = true;
    const auto busy = manager.switch_controllers({ { "writer" }, {} });
    EXPECT_EQ(busy.request_id, 0u);
    EXPECT_NE(busy.message.find("in progress"), std::string::npos);
    resume_update.release();
    const auto deadline = std::chrono::steady_clock::now() + std::chrono::seconds(2);
    while(!stop_requested() && std::chrono::steady_clock::now() < deadline)
    {
      std::this_thread::sleep_for(std::chrono::milliseconds(1));
    }
    EXPECT_TRUE(stop_requested());
    EXPECT_TRUE(manager.running());
    EXPECT_EQ(controller("writer").get_state().id(), lifecycle_msgs::msg::State::PRIMARY_STATE_ACTIVE);
  };
  const auto result = manager.switch_controllers({ { "standby" }, { "writer" } });
  manager.stop();
  EXPECT_TRUE(inspected);
  EXPECT_EQ(result.request_id, 0u);
  EXPECT_EQ(result.status, ControllerSwitchStatus::kFailed);
  EXPECT_FALSE(manager.switch_result(1));
  EXPECT_TRUE(active_controllers().empty());
  EXPECT_EQ(drive.reads.size(), 2u);
}

TEST_F(ControlLoopTest, PendingSwitchFailsOnReadErrorAndIsNotReplayedAfterRestart)
{
  auto& drive = add_hardware("drive");
  drive.fail_read = 2;
  pause_first_update(add_probe("writer"));
  select_on_start({ "writer" });
  ASSERT_TRUE(manager.start());
  ASSERT_TRUE(update_entered.try_acquire_for(std::chrono::seconds(2)));
  const ControllerSwitchRequest satisfied{ { "writer" }, {} };
  const auto pending = manager.switch_controllers(satisfied);
  resume_update.release();
  ASSERT_NE(pending.request_id, 0u);
  const auto failed = wait_for_switch(pending.request_id);
  manager.stop();
  ASSERT_TRUE(failed);
  EXPECT_EQ(failed->status, ControllerSwitchStatus::kFailed);
  EXPECT_NE(failed->message.find("stopped"), std::string::npos);
  EXPECT_EQ(drive.writes.size(), 1u);

  ASSERT_TRUE(manager.start());
  const auto next = manager.switch_controllers(satisfied);
  ASSERT_GT(next.request_id, pending.request_id);
  EXPECT_FALSE(manager.switch_result(pending.request_id));
  const auto done = wait_for_switch(next.request_id);
  ASSERT_TRUE(done);
  EXPECT_EQ(done->status, ControllerSwitchStatus::kSucceeded);
}

TEST_F(ControlLoopTest, SwitchValidationAcceptsStableStatesAndDoesNotChangeLoans)
{
  add_hardware("drive");
  auto& writer = add_probe("writer");
  auto& standby = add_probe("standby");
  std::string error;
  EXPECT_FALSE(validate_switch({ { "writer" }, {} }, error));
  EXPECT_NE(error.find("writer"), std::string::npos);
  EXPECT_NE(error.find("unconfigured"), std::string::npos);
  ASSERT_NO_FATAL_FAILURE(prepare_interfaces());
  ASSERT_TRUE(register_references());
  ASSERT_TRUE(activate("writer"));

  EXPECT_TRUE(validate_switch({ { "standby" }, { "writer" } }, error));
  EXPECT_TRUE(error.empty());
  EXPECT_TRUE(validate_switch({ { "writer" }, {} }, error));
  EXPECT_TRUE(validate_switch({ {}, { "standby" } }, error));
  EXPECT_TRUE(validate_switch({ { "writer" }, { "standby" } }, error));
  EXPECT_EQ(writer.get_state().id(), lifecycle_msgs::msg::State::PRIMARY_STATE_ACTIVE);
  EXPECT_EQ(standby.get_state().id(), lifecycle_msgs::msg::State::PRIMARY_STATE_INACTIVE);
  EXPECT_TRUE(resources().command_interface_is_claimed("drive/position"));
  EXPECT_FALSE(info("standby").has_assigned_interfaces());

  ASSERT_EQ(standby.get_node()->shutdown().id(), lifecycle_msgs::msg::State::PRIMARY_STATE_FINALIZED);
  EXPECT_FALSE(validate_switch({ { "writer" }, { "standby" } }, error));
  EXPECT_NE(error.find("standby"), std::string::npos);
  EXPECT_NE(error.find("finalized"), std::string::npos);
  EXPECT_EQ(active_controllers(), std::vector<std::string>{ "writer" });
}

TEST_F(ControlLoopTest, SwitchPlanKeepsUnaffectedOrderAndFiltersAlreadySatisfiedEntries)
{
  add_hardware("drive");
  add_probe("base");
  for(const auto* name : { "upper", "lower", "hands", "replacement", "extra", "idle" })
  {
    add_probe(name).commands = { controller_interface::interface_configuration_type::NONE };
  }
  ASSERT_NO_FATAL_FAILURE(prepare_interfaces());
  ASSERT_TRUE(register_references());
  const std::vector<std::string> original{ "base", "upper", "lower", "hands" };
  ASSERT_TRUE(activate_batch(original));

  std::string error;
  const ControllerSwitchRequest request{ { "replacement", "upper", "extra" }, { "lower", "idle", "base" } };
  ASSERT_TRUE(prepare_switch(request, error)) << error;
  EXPECT_EQ(controller_names(switch_plan.activate), (std::vector<std::string>{ "replacement", "extra" }));
  EXPECT_EQ(controller_names(switch_plan.deactivate), (std::vector<std::string>{ "lower", "base" }));
  EXPECT_EQ(controller_names(switch_plan.next_active_controllers),
            (std::vector<std::string>{ "upper", "hands", "replacement", "extra" }));

  EXPECT_EQ(active_controllers(), original);
  EXPECT_TRUE(resources().command_interface_is_claimed("drive/position"));
  EXPECT_EQ(controller("lower").get_state().id(), lifecycle_msgs::msg::State::PRIMARY_STATE_ACTIVE);
  EXPECT_EQ(controller("replacement").get_state().id(), lifecycle_msgs::msg::State::PRIMARY_STATE_INACTIVE);
  EXPECT_FALSE(info("replacement").has_assigned_interfaces());

  ASSERT_TRUE(prepare_switch({ { "upper" }, { "idle" } }, error)) << error;
  EXPECT_TRUE(switch_plan.activate.empty());
  EXPECT_TRUE(switch_plan.deactivate.empty());
  EXPECT_EQ(controller_names(switch_plan.next_active_controllers), original);
}

TEST_F(ControlLoopTest, SwitchPlanSupportsOneSidedRequestsAndClearsStalePlansOnError)
{
  add_hardware("drive");
  add_probe("writer");
  ASSERT_NO_FATAL_FAILURE(prepare_interfaces());
  ASSERT_TRUE(register_references());
  std::string error;
  ASSERT_TRUE(prepare_switch({ { "writer" }, {} }, error)) << error;
  EXPECT_EQ(controller_names(switch_plan.activate), std::vector<std::string>{ "writer" });
  EXPECT_TRUE(switch_plan.deactivate.empty());
  EXPECT_EQ(switch_plan.next_active_controllers, switch_plan.activate);
  EXPECT_TRUE(active_controllers().empty());
  check_claims(false);

  ASSERT_TRUE(activate("writer"));
  ASSERT_TRUE(prepare_switch({ {}, { "writer" } }, error)) << error;
  EXPECT_TRUE(switch_plan.activate.empty());
  EXPECT_EQ(controller_names(switch_plan.deactivate), std::vector<std::string>{ "writer" });
  EXPECT_TRUE(switch_plan.next_active_controllers.empty());
  EXPECT_FALSE(prepare_switch({ { "missing" }, { "writer" } }, error));
  EXPECT_NE(error.find("missing"), std::string::npos);
  EXPECT_TRUE(switch_plan.activate.empty());
  EXPECT_TRUE(switch_plan.deactivate.empty());
  EXPECT_TRUE(switch_plan.next_active_controllers.empty());
  EXPECT_EQ(active_controllers(), std::vector<std::string>{ "writer" });
  EXPECT_TRUE(resources().command_interface_is_claimed("drive/position"));
}

TEST_F(ControlLoopTest, G1SwitchCannotTakeWaistFromAnActivePassThrough)
{
  ASSERT_TRUE(initialize_simulation());
  auto& hold = add_probe("hold");
  const std::string key = "waist_controller/waist_yaw_joint/position";
  hold.commands = { controller_interface::interface_configuration_type::INDIVIDUAL, { key } };
  ASSERT_TRUE(manager.start());
  const std::string lower = "lower_body_passthrough_controller";
  const auto partial = manager.switch_controllers({ { "hold" }, {}, true });
  EXPECT_EQ(partial.request_id, 0u);
  EXPECT_NE(partial.message.find(lower), std::string::npos);
  EXPECT_NE(partial.message.find("no replacement"), std::string::npos);
  EXPECT_TRUE(info(lower).has_assigned_interfaces());
  const auto conflict = manager.switch_controllers({ { "hold" }, { "upper_body_passthrough_controller" } });
  EXPECT_EQ(conflict.status, ControllerSwitchStatus::kFailed);
  EXPECT_EQ(conflict.request_id, 0u);
  EXPECT_NE(conflict.message.find(key), std::string::npos);
  EXPECT_NE(conflict.message.find(lower), std::string::npos);
  EXPECT_NE(conflict.message.find("hold"), std::string::npos);
  const auto handoff = manager.switch_controllers({ { "hold" }, { lower } });
  ASSERT_NE(handoff.request_id, 0u);
  const auto result = wait_for_switch(handoff.request_id);
  ASSERT_TRUE(result);
  EXPECT_EQ(result->status, ControllerSwitchStatus::kSucceeded);
  EXPECT_EQ(info("hold").command_interfaces, std::vector<std::string>{ key });
  EXPECT_FALSE(info(lower).has_assigned_interfaces());
  EXPECT_EQ(controller(lower).get_state().id(), lifecycle_msgs::msg::State::PRIMARY_STATE_INACTIVE);
  EXPECT_TRUE(resources().command_interface_is_claimed(key));
  EXPECT_FALSE(resources().command_interface_is_claimed("waist_controller/waist_yaw_joint/velocity"));
  EXPECT_EQ(controller("upper_body_passthrough_controller").get_state().id(),
            lifecycle_msgs::msg::State::PRIMARY_STATE_ACTIVE);

  const auto back = manager.switch_controllers({ { lower }, { "hold" } });
  ASSERT_NE(back.request_id, 0u) << back.message;
  const auto resumed = wait_for_switch(back.request_id);
  ASSERT_TRUE(resumed);
  EXPECT_EQ(resumed->status, ControllerSwitchStatus::kSucceeded);
  EXPECT_TRUE(resources().command_interface_is_claimed(key));
  EXPECT_TRUE(resources().command_interface_is_claimed("waist_controller/waist_yaw_joint/velocity"));
  EXPECT_FALSE(info("hold").has_assigned_interfaces());
  EXPECT_EQ(controller(lower).get_state().id(), lifecycle_msgs::msg::State::PRIMARY_STATE_ACTIVE);
}

TEST_F(ControlLoopTest, G1ActivateOnlyReplacesLowerBodyWriterAndKeepsJointControllers)
{
  ASSERT_TRUE(initialize_simulation());
  auto& replacement = add_probe("replacement");
  ASSERT_TRUE(manager.start());
  const std::string lower = "lower_body_passthrough_controller";
  const auto commands = info(lower).command_interfaces;
  ASSERT_FALSE(commands.empty());
  replacement.commands = { controller_interface::interface_configuration_type::INDIVIDUAL, commands };
  const auto handoff = [&](const std::string& target, const std::string& previous) {
    const auto accepted = manager.switch_controllers({ { target }, {}, true });
    ASSERT_NE(accepted.request_id, 0u) << accepted.message;
    const auto result = wait_for_switch(accepted.request_id);
    ASSERT_TRUE(result);
    ASSERT_EQ(result->status, ControllerSwitchStatus::kSucceeded) << result->message;
    EXPECT_EQ(info(target).command_interfaces, commands);
    EXPECT_FALSE(info(previous).has_assigned_interfaces());
    EXPECT_EQ(controller(previous).get_state().id(), lifecycle_msgs::msg::State::PRIMARY_STATE_INACTIVE);
    for(const auto* retained : { "left_leg_controller", "right_leg_controller", "waist_controller",
                                 "upper_body_passthrough_controller" })
    {
      EXPECT_EQ(controller(retained).get_state().id(), lifecycle_msgs::msg::State::PRIMARY_STATE_ACTIVE);
    }
  };
  ASSERT_NO_FATAL_FAILURE(handoff("replacement", lower));
  ASSERT_NO_FATAL_FAILURE(handoff(lower, "replacement"));
}

TEST_F(ControlLoopTest, AutomaticHandoffRequiresNamedCommandsAndHonorsAllRequestedControllers)
{
  add_hardware("drive");
  add_probe("both").commands = { controller_interface::interface_configuration_type::INDIVIDUAL,
                                 { "drive/position", "drive/velocity" } };
  add_probe("position").commands = { controller_interface::interface_configuration_type::INDIVIDUAL,
                                     { "drive/position" } };
  add_probe("velocity").commands = { controller_interface::interface_configuration_type::INDIVIDUAL,
                                     { "drive/velocity" } };
  add_probe("all");
  ASSERT_NO_FATAL_FAILURE(prepare_interfaces());
  ASSERT_TRUE(register_references());
  ASSERT_TRUE(activate("both"));
  std::string error;
  EXPECT_FALSE(prepare_switch({ { "all" }, {}, true }, error));
  EXPECT_FALSE(prepare_switch({ { "position", "velocity", "both" }, {}, true }, error));
  EXPECT_FALSE(prepare_switch({ { "position", "velocity" }, {} }, error));
  ASSERT_TRUE(prepare_switch({ { "position", "velocity" }, {}, true }, error)) << error;
  EXPECT_EQ(controller_names(switch_plan.deactivate), std::vector<std::string>{ "both" });
  EXPECT_EQ(controller_names(switch_plan.next_active_controllers),
            (std::vector<std::string>{ "position", "velocity" }));
  EXPECT_EQ(active_controllers(), std::vector<std::string>{ "both" });
}

TEST_F(ControlLoopTest, SwitchPlanAllowsOnlyReleasedCommandInterfacesAndSharesFeedback)
{
  add_hardware("drive");
  auto& old = add_probe("old");
  old.commands = { controller_interface::interface_configuration_type::INDIVIDUAL, { "drive/position" } };
  auto& replacement = add_probe("replacement");
  replacement.commands = old.commands;
  auto& velocity = add_probe("velocity");
  velocity.commands = { controller_interface::interface_configuration_type::INDIVIDUAL, { "drive/velocity" } };
  add_feedback_controller();
  ASSERT_NO_FATAL_FAILURE(prepare_interfaces());
  ASSERT_TRUE(register_references());
  ASSERT_TRUE(activate_batch({ "old", "velocity" }));

  std::string error;
  EXPECT_FALSE(prepare_switch({ { "replacement" }, { "velocity" } }, error));
  EXPECT_NE(error.find("drive/position"), std::string::npos);
  EXPECT_NE(error.find("old"), std::string::npos);
  EXPECT_NE(error.find("replacement"), std::string::npos);
  EXPECT_TRUE(switch_plan.next_active_controllers.empty());

  ASSERT_TRUE(prepare_switch({ { "replacement", "feedback" }, { "old" } }, error)) << error;
  EXPECT_TRUE(error.empty());
  EXPECT_EQ(controller_names(switch_plan.next_active_controllers),
            (std::vector<std::string>{ "velocity", "replacement", "feedback" }));
  EXPECT_EQ(active_controllers(), (std::vector<std::string>{ "old", "velocity" }));
  EXPECT_TRUE(resources().command_interface_is_claimed("drive/position"));
  EXPECT_FALSE(info("replacement").has_assigned_interfaces());
  EXPECT_FALSE(info("feedback").has_assigned_interfaces());
}

TEST_F(ControlLoopTest, SwitchPlanRejectsTwoNewWritersDuplicateCommandsAndMissingInterfaces)
{
  add_hardware("drive");
  auto& first = add_probe("first");
  first.commands = { controller_interface::interface_configuration_type::INDIVIDUAL, { "drive/position" } };
  auto& second = add_probe("second");
  second.commands = first.commands;
  ASSERT_NO_FATAL_FAILURE(prepare_interfaces());
  ASSERT_TRUE(register_references());

  std::string error;
  EXPECT_FALSE(prepare_switch({ { "first", "second" }, {} }, error));
  EXPECT_NE(error.find("first"), std::string::npos);
  EXPECT_NE(error.find("second"), std::string::npos);
  EXPECT_NE(error.find("drive/position"), std::string::npos);
  EXPECT_TRUE(switch_plan.activate.empty());
  second.commands.names = { "drive/position", "drive/position" };
  EXPECT_FALSE(prepare_switch({ { "second" }, {} }, error));
  EXPECT_NE(error.find("drive/position"), std::string::npos);
  second.commands.names = { "drive/missing" };
  EXPECT_FALSE(prepare_switch({ { "second" }, {} }, error));
  EXPECT_NE(error.find("drive/missing"), std::string::npos);
  second.commands.names.clear();
  second.states = { controller_interface::interface_configuration_type::INDIVIDUAL, { "drive/no_feedback" } };
  EXPECT_FALSE(prepare_switch({ { "second" }, {} }, error));
  EXPECT_NE(error.find("drive/no_feedback"), std::string::npos);
  EXPECT_TRUE(active_controllers().empty());
  check_claims(false);
}

TEST_F(ControlLoopTest, SwitchPlanRespectsExternalAndPreassignedCommandLoans)
{
  add_hardware("drive");
  add_probe("reserved");
  add_probe("other");
  ASSERT_NO_FATAL_FAILURE(prepare_interfaces());
  ASSERT_TRUE(register_references());
  std::string error;
  {
    auto loan = resources().claim_command_interface("drive/velocity");
    EXPECT_FALSE(prepare_switch({ { "reserved" }, {} }, error));
    EXPECT_NE(error.find("drive/velocity"), std::string::npos);
    EXPECT_NE(error.find("external"), std::string::npos);
    EXPECT_FALSE(resources().command_interface_is_claimed("drive/position"));
    EXPECT_TRUE(resources().command_interface_is_claimed("drive/velocity"));
  }
  ASSERT_TRUE(assign_interfaces("reserved"));
  EXPECT_TRUE(prepare_switch({ { "reserved" }, {} }, error)) << error;
  EXPECT_FALSE(prepare_switch({ { "other" }, { "reserved" } }, error));
  EXPECT_NE(error.find("reserved"), std::string::npos);
  EXPECT_TRUE(info("reserved").has_assigned_interfaces());
  release_interfaces("reserved");
  check_claims(false);
}

TEST_F(ControlLoopTest, SwitchPlanProjectsReferenceAvailabilityAndPreservesExistingAllSelection)
{
  add_hardware("drive");
  add_probe("motor");
  auto& passthrough = add_probe("passthrough");
  passthrough.commands = { controller_interface::interface_configuration_type::INDIVIDUAL, { "motor/target" } };
  add_probe("hold").commands = passthrough.commands;
  ASSERT_NO_FATAL_FAILURE(prepare_interfaces());
  ASSERT_TRUE(register_references());

  std::string error;
  EXPECT_FALSE(prepare_switch({ { "passthrough" }, {} }, error));
  EXPECT_NE(error.find("motor/target"), std::string::npos);
  ASSERT_TRUE(prepare_switch({ { "motor", "passthrough" }, {} }, error)) << error;
  EXPECT_FALSE(resources().command_interface_is_available("motor/target"));
  ASSERT_TRUE(activate_batch({ "motor", "passthrough" }));

  EXPECT_FALSE(prepare_switch({ { "hold" }, {} }, error));
  EXPECT_NE(error.find("passthrough"), std::string::npos);
  EXPECT_NE(error.find("motor/target"), std::string::npos);
  ASSERT_TRUE(prepare_switch({ { "hold" }, { "passthrough" } }, error)) << error;
  EXPECT_FALSE(prepare_switch({ {}, { "motor" } }, error));
  EXPECT_NE(error.find("motor/target"), std::string::npos);
  EXPECT_FALSE(prepare_switch({ { "hold" }, { "passthrough", "motor" } }, error));
  EXPECT_NE(error.find("motor/target"), std::string::npos);
  ASSERT_TRUE(prepare_switch({ {}, { "passthrough", "motor" } }, error)) << error;
  EXPECT_TRUE(resources().command_interface_is_claimed("motor/target"));
  EXPECT_EQ(active_controllers(), (std::vector<std::string>{ "motor", "passthrough" }));
}

TEST_F(ControlLoopTest, SwitchPlanExpandsAllAfterWithdrawingOldReferencesAndOpeningNewOnes)
{
  add_hardware("drive");
  add_probe("old").commands = { controller_interface::interface_configuration_type::NONE };
  add_probe("provider").commands = { controller_interface::interface_configuration_type::NONE };
  add_probe("all");
  auto& writer = add_probe("writer");
  writer.commands = { controller_interface::interface_configuration_type::INDIVIDUAL, { "provider/target" } };
  ASSERT_NO_FATAL_FAILURE(prepare_interfaces());
  ASSERT_TRUE(register_references());
  ASSERT_TRUE(activate("old"));

  std::string error;
  EXPECT_FALSE(prepare_switch({ { "provider", "all", "writer" }, { "old" } }, error));
  EXPECT_NE(error.find("provider/target"), std::string::npos);
  EXPECT_NE(error.find("all"), std::string::npos);
  EXPECT_NE(error.find("writer"), std::string::npos);
  ASSERT_TRUE(prepare_switch({ { "provider", "all" }, { "old" } }, error)) << error;
  EXPECT_TRUE(resources().command_interface_is_available("old/target"));
  EXPECT_FALSE(resources().command_interface_is_available("provider/target"));
  check_claims(false);
}

TEST_F(ControlLoopTest, SwitchPlanOrdersShuffledChainAndStopsConsumersFirst)
{
  add_hardware("drive");
  add_probe("motor");
  add_probe("arm").commands = { controller_interface::interface_configuration_type::INDIVIDUAL, { "motor/target" } };
  add_probe("planner").commands = { controller_interface::interface_configuration_type::INDIVIDUAL, { "arm/target" } };
  ASSERT_NO_FATAL_FAILURE(prepare_interfaces());
  ASSERT_TRUE(register_references());
  const std::vector<std::string> shuffled{ "planner", "motor", "arm" };
  const std::vector<std::string> chain{ "motor", "arm", "planner" };
  std::string error;
  ASSERT_TRUE(prepare_switch({ shuffled, {} }, error)) << error;
  EXPECT_EQ(controller_names(switch_plan.activate), chain);
  EXPECT_EQ(controller_names(switch_plan.next_active_controllers), chain);
  EXPECT_TRUE(active_controllers().empty());
  check_claims(false);

  ASSERT_TRUE(activate_batch(shuffled));
  EXPECT_EQ(active_controllers(), chain);
  ASSERT_TRUE(prepare_switch({ {}, { "motor", "planner", "arm" } }, error)) << error;
  EXPECT_EQ(controller_names(switch_plan.deactivate), (std::vector<std::string>{ "planner", "arm", "motor" }));
  EXPECT_TRUE(switch_plan.next_active_controllers.empty());
  EXPECT_FALSE(prepare_switch({ {}, { "motor", "arm" } }, error));
  EXPECT_NE(error.find("planner"), std::string::npos);
  EXPECT_NE(error.find("arm/target"), std::string::npos);
  EXPECT_TRUE(switch_plan.deactivate.empty());
  EXPECT_FALSE(deactivate_batch({ "arm" }));
  EXPECT_EQ(active_controllers(), chain);
  ASSERT_TRUE(deactivate_batch(shuffled));
  EXPECT_TRUE(active_controllers().empty());
  check_claims(false);
}

TEST_F(ControlLoopTest, SwitchPlanOrdersMultipleProvidersAndKeepsReadyNodesStable)
{
  add_hardware("drive");
  for(const auto* name : { "left", "right", "other" })
  {
    add_probe(name).commands = { controller_interface::interface_configuration_type::NONE };
  }
  add_probe("both").commands = { controller_interface::interface_configuration_type::INDIVIDUAL,
                                 { "left/target", "right/target" } };
  ASSERT_NO_FATAL_FAILURE(prepare_interfaces());
  ASSERT_TRUE(register_references());

  std::string error;
  EXPECT_FALSE(prepare_switch({ { "both", "right" }, {} }, error));
  EXPECT_NE(error.find("left/target"), std::string::npos);
  EXPECT_NE(error.find("both"), std::string::npos);
  ASSERT_TRUE(prepare_switch({ { "both", "right", "left", "other" }, {} }, error)) << error;
  EXPECT_EQ(controller_names(switch_plan.activate), (std::vector<std::string>{ "right", "left", "both", "other" }));

  ASSERT_TRUE(activate("right"));
  ASSERT_TRUE(prepare_switch({ { "both", "left" }, {} }, error)) << error;
  EXPECT_EQ(controller_names(switch_plan.activate), (std::vector<std::string>{ "left", "both" }));
  EXPECT_EQ(controller_names(switch_plan.next_active_controllers),
            (std::vector<std::string>{ "right", "left", "both" }));
  EXPECT_EQ(active_controllers(), std::vector<std::string>{ "right" });
}

TEST_F(ControlLoopTest, SwitchPlanRejectsSelfAndIndirectCyclesBeforeLifecycleCallbacks)
{
  add_hardware("drive");
  add_probe("a").commands = { controller_interface::interface_configuration_type::INDIVIDUAL, { "b/target" } };
  add_probe("b").commands = { controller_interface::interface_configuration_type::INDIVIDUAL, { "c/target" } };
  add_probe("c").commands = { controller_interface::interface_configuration_type::INDIVIDUAL, { "a/target" } };
  add_probe("self").commands = { controller_interface::interface_configuration_type::INDIVIDUAL, { "self/target" } };
  auto& independent = add_probe("independent");
  independent.commands = { controller_interface::interface_configuration_type::NONE };
  ASSERT_NO_FATAL_FAILURE(prepare_interfaces());
  ASSERT_TRUE(register_references());
  int calls = 0;
  independent.get_node()->register_on_activate([&](const auto&) {
    ++calls;
    return controller_interface::CallbackReturn::SUCCESS;
  });

  std::string error;
  EXPECT_FALSE(prepare_switch({ { "self" }, {} }, error));
  EXPECT_NE(error.find("self -> self"), std::string::npos);
  const std::vector<std::string> cyclic{ "independent", "a", "b", "c" };
  EXPECT_FALSE(prepare_switch({ cyclic, {} }, error));
  EXPECT_NE(error.find("cycle"), std::string::npos);
  EXPECT_NE(error.find("a ->"), std::string::npos);
  EXPECT_NE(error.find("b ->"), std::string::npos);
  EXPECT_NE(error.find("c ->"), std::string::npos);
  EXPECT_EQ(error.find("independent"), std::string::npos);
  EXPECT_TRUE(switch_plan.next_active_controllers.empty());
  EXPECT_TRUE(switch_plan.command_configs.empty());
  EXPECT_FALSE(activate_batch(cyclic));
  EXPECT_EQ(calls, 0);
  EXPECT_TRUE(active_controllers().empty());
  check_claims(false);
  // Unselected cycles must not prevent independent controllers from running.
  EXPECT_TRUE(prepare_switch({ { "independent" }, {} }, error)) << error;
}

TEST_F(ControlLoopTest, SwitchDependenciesUseExactRegisteredKeysAndActualLoans)
{
  add_hardware("drive");
  auto& motor = add_probe("drive");
  motor.commands = { controller_interface::interface_configuration_type::INDIVIDUAL, { "drive/position" } };
  auto& consumer = add_probe("consumer");
  consumer.commands = { controller_interface::interface_configuration_type::INDIVIDUAL, { "drive/target" } };
  ASSERT_NO_FATAL_FAILURE(prepare_interfaces());
  ASSERT_TRUE(register_references());
  std::string error;
  ASSERT_TRUE(prepare_switch({ { "consumer", "drive" }, {} }, error)) << error;
  EXPECT_EQ(controller_names(switch_plan.activate), (std::vector<std::string>{ "drive", "consumer" }));
  ASSERT_TRUE(activate_batch({ "drive", "consumer" }));
  consumer.commands = { controller_interface::interface_configuration_type::NONE };
  EXPECT_FALSE(prepare_switch({ {}, { "drive" } }, error));
  EXPECT_NE(error.find("drive/target"), std::string::npos);
  ASSERT_TRUE(prepare_switch({ {}, { "drive", "consumer" } }, error)) << error;
  EXPECT_EQ(controller_names(switch_plan.deactivate), (std::vector<std::string>{ "consumer", "drive" }));
}

TEST_F(ControlLoopTest, StartupSelectionLeavesDisabledControllersConfiguredWithoutLoans)
{
  add_hardware("drive");
  auto& writer = add_probe("writer");
  auto& standby = add_probe("standby");
  select_on_start({ "writer" });
  ASSERT_TRUE(manager.start());
  EXPECT_EQ(active_controllers(), std::vector<std::string>{ "writer" });
  EXPECT_EQ(writer.get_state().id(), lifecycle_msgs::msg::State::PRIMARY_STATE_ACTIVE);
  EXPECT_EQ(standby.get_state().id(), lifecycle_msgs::msg::State::PRIMARY_STATE_INACTIVE);
  EXPECT_FALSE(info("standby").has_assigned_interfaces());
  EXPECT_FALSE(resources().command_interface_is_available("standby/target"));
  manager.stop();
  EXPECT_TRUE(active_controllers().empty());
  select_on_start({});
  ASSERT_TRUE(manager.start());
  EXPECT_TRUE(active_controllers().empty());
  EXPECT_FALSE(info("writer").has_assigned_interfaces());
  EXPECT_FALSE(info("standby").has_assigned_interfaces());
  check_claims(false);
  manager.stop();
}

TEST_F(ControlLoopTest, StopsChainInReverseOrderBeforeHardware)
{
  auto& drive = add_hardware("drive");
  auto& motor = add_probe("motor");
  auto& arm = add_probe("arm");
  arm.commands = { controller_interface::interface_configuration_type::INDIVIDUAL, { "motor/target" } };
  const std::vector<std::string> chain{ "motor", "arm" };
  select_on_start(chain);
  std::vector<std::string> stopped;
  for(const auto& name : chain)
  {
    controller(name).get_node()->register_on_deactivate([&, name](const rclcpp_lifecycle::State&) {
      EXPECT_EQ(drive.deactivations, 0);
      EXPECT_TRUE(info(name).has_assigned_interfaces());
      stopped.push_back(name);
      return controller_interface::CallbackReturn::SUCCESS;
    });
  }
  ASSERT_TRUE(manager.start());
  EXPECT_EQ(active_controllers(), chain);
  EXPECT_TRUE(resources().command_interface_is_claimed("motor/target"));
  manager.stop();
  EXPECT_EQ(stopped, (std::vector<std::string>{ "arm", "motor" }));
  EXPECT_TRUE(active_controllers().empty());
  EXPECT_EQ(motor.get_state().id(), lifecycle_msgs::msg::State::PRIMARY_STATE_INACTIVE);
  EXPECT_EQ(drive.deactivations, 1);
  check_claims(false);
}

TEST_F(ControlLoopTest, FailedStartupActivationRollsBackBeforeFirstReadAndCanRetry)
{
  auto& drive = add_hardware("drive");
  auto& motor = add_probe("motor");
  auto& arm = add_probe("arm");
  arm.commands = { controller_interface::interface_configuration_type::INDIVIDUAL, { "motor/target" } };
  select_on_start({ "motor", "arm" });
  int calls = 0;
  arm.get_node()->register_on_activate([&](const rclcpp_lifecycle::State&) {
    return ++calls == 1 ? controller_interface::CallbackReturn::FAILURE : controller_interface::CallbackReturn::SUCCESS;
  });
  ASSERT_FALSE(manager.start());
  EXPECT_TRUE(active_controllers().empty());
  EXPECT_FALSE(manager.running());
  EXPECT_TRUE(drive.reads.empty());
  EXPECT_EQ(drive.deactivations, 1);
  EXPECT_EQ(motor.get_state().id(), lifecycle_msgs::msg::State::PRIMARY_STATE_INACTIVE);
  EXPECT_FALSE(resources().command_interface_is_available("motor/target"));
  check_claims(false);
  ASSERT_TRUE(manager.start());
  manager.stop();
  EXPECT_EQ(motor.exports, 1);
  EXPECT_EQ(calls, 2);
  EXPECT_TRUE(active_controllers().empty());
}

TEST_F(ControlLoopTest, StopContinuesAfterBlockedControllerAndRetriesOnlyRemainingOnes)
{
  auto& drive = add_hardware("drive");
  auto& first = add_probe("first");
  auto& blocked = add_probe("blocked");
  auto& last = add_probe("last");
  first.commands = { controller_interface::interface_configuration_type::NONE };
  blocked.commands = { controller_interface::interface_configuration_type::INDIVIDUAL, { "drive/position" } };
  last.commands = { controller_interface::interface_configuration_type::INDIVIDUAL, { "drive/velocity" } };
  select_on_start({ "first", "blocked", "last" });
  ASSERT_TRUE(manager.start());
  {
    auto loan = resources().claim_command_interface("blocked/target");
    manager.stop();
    EXPECT_FALSE(manager.running());
    EXPECT_EQ(active_controllers(), std::vector<std::string>{ "blocked" });
    EXPECT_EQ(first.get_state().id(), lifecycle_msgs::msg::State::PRIMARY_STATE_INACTIVE);
    EXPECT_EQ(last.get_state().id(), lifecycle_msgs::msg::State::PRIMARY_STATE_INACTIVE);
    EXPECT_EQ(blocked.get_state().id(), lifecycle_msgs::msg::State::PRIMARY_STATE_ACTIVE);
    EXPECT_TRUE(info("blocked").has_assigned_interfaces());
    EXPECT_EQ(drive.deactivations, 1);
    EXPECT_FALSE(manager.start());
  }
  manager.stop();
  EXPECT_TRUE(active_controllers().empty());
  EXPECT_FALSE(info("blocked").has_assigned_interfaces());
  EXPECT_EQ(drive.deactivations, 1);
  ASSERT_TRUE(manager.start());
  manager.stop();
}

TEST_F(ControlLoopTest, RosShutdownCompletesControllerTransitionsBeforeInvalidatingTheContext)
{
  auto& drive = add_hardware("drive");
  auto& arm = add_probe("arm");
  select_on_start({ "arm" });
  bool stopped_with_valid_context = false;
  arm.get_node()->register_on_deactivate([&](const rclcpp_lifecycle::State&) {
    stopped_with_valid_context = rclcpp::ok();
    return controller_interface::CallbackReturn::SUCCESS;
  });
  ASSERT_TRUE(manager.start());
  rclcpp::shutdown();
  manager.stop();
  EXPECT_TRUE(stopped_with_valid_context);
  EXPECT_EQ(arm.get_state().id(), lifecycle_msgs::msg::State::PRIMARY_STATE_INACTIVE);
  EXPECT_TRUE(active_controllers().empty());
  EXPECT_FALSE(info("arm").has_assigned_interfaces());
  EXPECT_EQ(drive.deactivations, 1);
}

TEST_F(ControlLoopTest, RosShutdownDuringActivationCleansUpBeforeLaunchingWorker)
{
  auto& drive = add_hardware("drive");
  auto& arm = add_probe("arm");
  select_on_start({ "arm" });
  std::jthread shutdown;
  arm.get_node()->register_on_activate([&](const rclcpp_lifecycle::State&) {
    shutdown = std::jthread([] { rclcpp::shutdown(); });
    const auto deadline = std::chrono::steady_clock::now() + std::chrono::seconds(2);
    while(!stop_requested() && std::chrono::steady_clock::now() < deadline)
    {
      std::this_thread::sleep_for(std::chrono::milliseconds(1));
    }
    return controller_interface::CallbackReturn::SUCCESS;
  });
  EXPECT_FALSE(manager.start());
  ASSERT_TRUE(shutdown.joinable());
  shutdown.join();
  EXPECT_FALSE(manager.running());
  EXPECT_TRUE(drive.reads.empty());
  EXPECT_EQ(drive.deactivations, 1);
  EXPECT_TRUE(active_controllers().empty());
  EXPECT_EQ(arm.get_state().id(), lifecycle_msgs::msg::State::PRIMARY_STATE_INACTIVE);
}

TEST_F(ControlLoopTest, PreservesDeclaredOrderAndSharesFeedbackAcrossRestarts)
{
  add_hardware("drive");
  auto& writer = add_probe("writer");
  writer.commands = { controller_interface::interface_configuration_type::INDIVIDUAL,
                      { "drive/velocity", "drive/position" } };
  writer.states = writer.commands;
  auto& reader = add_probe("reader");
  reader.commands = { controller_interface::interface_configuration_type::NONE };
  select_on_start({ "writer", "reader" });
  for(int cycle = 0; cycle < 2; ++cycle)
  {
    ASSERT_TRUE(manager.start());
    EXPECT_EQ(writer.exports, 1);
    EXPECT_EQ(reader.exports, 1);
    EXPECT_EQ(info("writer").command_interfaces, writer.commands.names);
    EXPECT_EQ(info("writer").state_interfaces, writer.states.names);
    EXPECT_TRUE(info("reader").command_interfaces.empty());
    EXPECT_EQ(info("reader").state_interfaces, resources().available_state_interfaces());
    EXPECT_NO_THROW(resources().claim_command_interface("writer/target"));
    ASSERT_EQ(writer.assigned_commands().size(), 2u);
    ASSERT_EQ(writer.assigned_states().size(), 2u);
    EXPECT_EQ(writer.assigned_commands()[0].get_name(), "drive/velocity");
    EXPECT_EQ(writer.assigned_commands()[1].get_name(), "drive/position");
    EXPECT_EQ(writer.assigned_states()[0].get_name(), "drive/velocity");
    EXPECT_EQ(writer.assigned_states()[1].get_name(), "drive/position");
    EXPECT_TRUE(reader.assigned_commands().empty());
    EXPECT_EQ(reader.assigned_states().size(), 2u);
    manager.stop();
    EXPECT_TRUE(writer.assigned_commands().empty());
    EXPECT_TRUE(writer.assigned_states().empty());
    EXPECT_TRUE(reader.assigned_states().empty());
    EXPECT_TRUE(info("writer").command_interfaces.empty());
    EXPECT_TRUE(info("writer").state_interfaces.empty());
    EXPECT_TRUE(info("reader").state_interfaces.empty());
    EXPECT_EQ(info("writer").reference_interfaces, std::vector<std::string>{ "writer/target" });
    EXPECT_TRUE(resources().command_interface_exists("writer/target"));
    EXPECT_FALSE(resources().command_interface_is_available("writer/target"));
    check_claims(false);
  }
  ASSERT_TRUE(unregister_references());
  EXPECT_TRUE(unregister_references());
  EXPECT_FALSE(resources().command_interface_exists("writer/target"));
  EXPECT_FALSE(resources().command_interface_exists("reader/target"));
  EXPECT_TRUE(info("writer").reference_interfaces.empty());
  EXPECT_TRUE(info("reader").reference_interfaces.empty());
  EXPECT_FALSE(writer.is_in_chained_mode());
  EXPECT_FALSE(reader.is_in_chained_mode());
  EXPECT_THROW(resources().get_controller_reference_interface_names("writer"), std::out_of_range);
}

TEST_F(ControlLoopTest, RegularAndChainableControllersShareTheSameRegistry)
{
  add_hardware("drive");
  add_probe("writer");
  ASSERT_NO_FATAL_FAILURE(add_feedback_controller());
  const auto& feedback = info("feedback");
  const auto& writer = info("writer");
  select_on_start({ "writer", "feedback" });
  const auto commands = resources().command_interface_keys();
  ASSERT_TRUE(manager.start());
  EXPECT_FALSE(feedback.controller->is_chainable());
  EXPECT_EQ(feedback.controller->get_state().id(), lifecycle_msgs::msg::State::PRIMARY_STATE_ACTIVE);
  EXPECT_TRUE(feedback.command_interfaces.empty());
  EXPECT_EQ(feedback.state_interfaces, resources().available_state_interfaces());
  EXPECT_TRUE(feedback.reference_interfaces.empty());
  EXPECT_THROW(resources().get_controller_reference_interface_names("feedback"), std::out_of_range);
  EXPECT_TRUE(writer.controller->is_in_chained_mode());
  EXPECT_EQ(std::set<std::string>(writer.command_interfaces.begin(), writer.command_interfaces.end()),
            std::set<std::string>(commands.begin(), commands.end()));
  EXPECT_EQ(writer.reference_interfaces, std::vector<std::string>{ "writer/target" });
  manager.stop();
  EXPECT_TRUE(feedback.state_interfaces.empty());
  EXPECT_TRUE(writer.command_interfaces.empty());
  EXPECT_TRUE(writer.state_interfaces.empty());
  EXPECT_EQ(writer.reference_interfaces, std::vector<std::string>{ "writer/target" });
}

TEST_F(ControlLoopTest, ActivatesOnlyTheSelectedG1ControllerAndReusesReferences)
{
  robot_config::RobotConfig config{ "moveit", "unitree_g1" };
  config.hardware.plugin = "robot_motion_hardware/MujocoHardware";
  const auto model = robot_model_interface::RobotModelFactory::create(config);
  ASSERT_TRUE(manager.initialize(config, *model));
  const std::string leg = "left_leg_controller";
  const std::string knee = "left_knee_joint/position";
  const auto input = leg + "/" + knee;
  EXPECT_FALSE(activate(leg));
  EXPECT_FALSE(deactivate(leg));
  ASSERT_NO_FATAL_FAILURE(prepare_interfaces());
  EXPECT_FALSE(activate(leg));
  EXPECT_FALSE(resources().command_interface_is_claimed(knee));
  ASSERT_TRUE(register_references());
  const auto references = info(leg).reference_interfaces;
  ASSERT_FALSE(references.empty());
  for(int cycle = 0; cycle < 2; ++cycle)
  {
    ASSERT_TRUE(activate(leg));
    ASSERT_TRUE(activate(leg));
    EXPECT_EQ(controller(leg).get_state().id(), lifecycle_msgs::msg::State::PRIMARY_STATE_ACTIVE);
    EXPECT_TRUE(resources().command_interface_is_claimed(knee));
    EXPECT_TRUE(resources().command_interface_is_available(input));
    EXPECT_FALSE(unregister_references(leg));
    EXPECT_EQ(controller("right_leg_controller").get_state().id(), lifecycle_msgs::msg::State::PRIMARY_STATE_INACTIVE);
    EXPECT_FALSE(resources().command_interface_is_claimed("right_knee_joint/position"));
    EXPECT_FALSE(resources().command_interface_is_available("right_leg_controller/right_knee_joint/position"));
    {
      auto loan = resources().claim_command_interface(input);
      EXPECT_FALSE(deactivate(leg));
      EXPECT_EQ(controller(leg).get_state().id(), lifecycle_msgs::msg::State::PRIMARY_STATE_ACTIVE);
      EXPECT_TRUE(resources().command_interface_is_claimed(knee));
    }
    ASSERT_TRUE(deactivate(leg));
    ASSERT_TRUE(deactivate(leg));
    EXPECT_EQ(controller(leg).get_state().id(), lifecycle_msgs::msg::State::PRIMARY_STATE_INACTIVE);
    EXPECT_FALSE(info(leg).has_assigned_interfaces());
    EXPECT_FALSE(resources().command_interface_is_claimed(knee));
    EXPECT_EQ(info(leg).reference_interfaces, references);
    for(const auto& key : references)
    {
      EXPECT_TRUE(resources().command_interface_exists(key));
      EXPECT_FALSE(resources().command_interface_is_available(key));
    }
  }
}

TEST_F(ControlLoopTest, ChainedControllersMustStopInConsumerFirstOrder)
{
  add_hardware("drive");
  auto& arm = add_probe("arm");
  auto& upper = add_probe("upper");
  upper.commands = { controller_interface::interface_configuration_type::INDIVIDUAL, { "arm/target" } };
  ASSERT_NO_FATAL_FAILURE(add_feedback_controller());
  ASSERT_NO_FATAL_FAILURE(prepare_interfaces());
  ASSERT_TRUE(register_references());
  EXPECT_FALSE(activate("upper"));
  EXPECT_FALSE(info("upper").has_assigned_interfaces());
  ASSERT_TRUE(activate("arm"));
  ASSERT_TRUE(activate("upper"));
  ASSERT_TRUE(activate("feedback"));
  EXPECT_EQ(info("feedback").state_interfaces, resources().available_state_interfaces());
  EXPECT_FALSE(deactivate("arm"));
  EXPECT_TRUE(resources().command_interface_is_claimed("arm/target"));
  EXPECT_EQ(arm.assigned_commands().size(), 2u);
  ASSERT_TRUE(deactivate("upper"));
  EXPECT_FALSE(resources().command_interface_is_claimed("arm/target"));
  ASSERT_TRUE(deactivate("arm"));
  EXPECT_TRUE(arm.assigned_commands().empty());
  EXPECT_EQ(controller("feedback").get_state().id(), lifecycle_msgs::msg::State::PRIMARY_STATE_ACTIVE);
  ASSERT_TRUE(deactivate("feedback"));
  EXPECT_FALSE(info("feedback").has_assigned_interfaces());
  check_claims(false);
}

TEST_F(ControlLoopTest, FailedActivationRollsBackNewLoansAndKeepsPreparedLoans)
{
  add_hardware("drive");
  auto& arm = add_probe("arm");
  ASSERT_NO_FATAL_FAILURE(prepare_interfaces());
  ASSERT_TRUE(register_references("arm"));
  int calls = 0;
  arm.get_node()->register_on_activate([&](const rclcpp_lifecycle::State&) {
    EXPECT_EQ(arm.assigned_commands().size(), 2u);
    EXPECT_FALSE(resources().command_interface_is_available("arm/target"));
    return ++calls < 3 ? controller_interface::CallbackReturn::FAILURE : controller_interface::CallbackReturn::SUCCESS;
  });
  EXPECT_FALSE(activate("arm"));
  EXPECT_FALSE(info("arm").has_assigned_interfaces());
  EXPECT_FALSE(resources().command_interface_is_available("arm/target"));
  check_claims(false);
  ASSERT_TRUE(assign_interfaces("arm"));
  EXPECT_FALSE(activate("arm"));
  check_claims(true);
  ASSERT_TRUE(activate("arm"));
  EXPECT_EQ(arm.exports, 1);
  ASSERT_TRUE(deactivate("arm"));
  check_claims(false);
}

TEST_F(ControlLoopTest, RejectedDeactivationRestoresReferencesAndKeepsLoans)
{
  add_hardware("drive");
  auto& arm = add_probe("arm");
  ASSERT_NO_FATAL_FAILURE(prepare_interfaces());
  ASSERT_TRUE(register_references("arm"));
  ASSERT_TRUE(activate("arm"));
  int calls = 0;
  arm.get_node()->register_on_deactivate([&](const rclcpp_lifecycle::State&) {
    EXPECT_EQ(arm.assigned_commands().size(), 2u);
    EXPECT_FALSE(resources().command_interface_is_available("arm/target"));
    return ++calls == 1 ? controller_interface::CallbackReturn::FAILURE : controller_interface::CallbackReturn::SUCCESS;
  });
  EXPECT_FALSE(deactivate("arm"));
  EXPECT_EQ(arm.get_state().id(), lifecycle_msgs::msg::State::PRIMARY_STATE_ACTIVE);
  EXPECT_TRUE(resources().command_interface_is_available("arm/target"));
  EXPECT_TRUE(resources().command_interface_is_claimed("drive/position"));
  ASSERT_TRUE(deactivate("arm"));
  EXPECT_EQ(calls, 2);
  EXPECT_FALSE(resources().command_interface_is_available("arm/target"));
  check_claims(false);
}

TEST_F(ControlLoopTest, LifecycleErrorDiscardsStaleReferencesBeforeReconfiguration)
{
  add_hardware("drive");
  auto& arm = add_probe("arm");
  arm.get_node()->register_on_error(
      [](const rclcpp_lifecycle::State&) { return controller_interface::CallbackReturn::SUCCESS; });
  int calls = 0;
  arm.get_node()->register_on_activate([&](const rclcpp_lifecycle::State&) {
    return ++calls == 1 ? controller_interface::CallbackReturn::ERROR : controller_interface::CallbackReturn::SUCCESS;
  });
  arm.get_node()->register_on_deactivate(
      [](const rclcpp_lifecycle::State&) { return controller_interface::CallbackReturn::ERROR; });
  for(int attempt = 0; attempt < 2; ++attempt)
  {
    ASSERT_NO_FATAL_FAILURE(prepare_interfaces());
    ASSERT_TRUE(register_references("arm"));
    if(attempt == 0)
    {
      EXPECT_FALSE(activate("arm"));
    }
    else
    {
      ASSERT_TRUE(activate("arm"));
      EXPECT_FALSE(deactivate("arm"));
    }
    EXPECT_EQ(arm.get_state().id(), lifecycle_msgs::msg::State::PRIMARY_STATE_UNCONFIGURED);
    EXPECT_FALSE(info("arm").has_assigned_interfaces());
    EXPECT_TRUE(info("arm").reference_interfaces.empty());
    EXPECT_FALSE(resources().command_interface_exists("arm/target"));
    check_claims(false);
  }
  EXPECT_EQ(arm.exports, 2);
}

TEST_F(ControlLoopTest, BatchActivatesOnlySelectedG1Groups)
{
  robot_config::RobotConfig config{ "moveit", "unitree_g1" };
  config.hardware.plugin = "robot_motion_hardware/MujocoHardware";
  const auto model = robot_model_interface::RobotModelFactory::create(config);
  ASSERT_TRUE(manager.initialize(config, *model));
  ASSERT_NO_FATAL_FAILURE(prepare_interfaces());
  ASSERT_TRUE(register_references());
  const std::vector<std::string> lower{ "left_leg_controller", "right_leg_controller", "waist_controller" };
  ASSERT_TRUE(activate_batch(lower));
  ASSERT_TRUE(activate_batch(lower));
  for(const auto& name : lower)
  {
    EXPECT_EQ(controller(name).get_state().id(), lifecycle_msgs::msg::State::PRIMARY_STATE_ACTIVE);
    EXPECT_TRUE(info(name).has_assigned_interfaces());
  }
  EXPECT_EQ(controller("left_arm_controller").get_state().id(), lifecycle_msgs::msg::State::PRIMARY_STATE_INACTIVE);
  EXPECT_FALSE(info("right_arm_controller").has_assigned_interfaces());
  ASSERT_TRUE(deactivate_batch(lower));
  ASSERT_TRUE(deactivate_batch(lower));
  for(const auto& name : lower)
  {
    EXPECT_EQ(controller(name).get_state().id(), lifecycle_msgs::msg::State::PRIMARY_STATE_INACTIVE);
    EXPECT_FALSE(info(name).has_assigned_interfaces());
    for(const auto& key : info(name).reference_interfaces)
    {
      EXPECT_FALSE(resources().command_interface_is_available(key));
    }
  }
  check_claims(false);
}

TEST_F(ControlLoopTest, BatchValidatesAllNamesBeforeCallbacks)
{
  add_hardware("drive");
  auto& arm = add_probe("arm");
  ASSERT_NO_FATAL_FAILURE(prepare_interfaces());
  ASSERT_TRUE(register_references());
  int calls = 0;
  const auto count = [&](const rclcpp_lifecycle::State&) {
    ++calls;
    return controller_interface::CallbackReturn::SUCCESS;
  };
  arm.get_node()->register_on_activate(count);
  arm.get_node()->register_on_deactivate(count);
  EXPECT_TRUE(activate_batch({}));
  EXPECT_FALSE(activate_batch({ "arm", "missing" }));
  EXPECT_FALSE(activate_batch({ "arm", "arm" }));
  EXPECT_EQ(calls, 0);
  ASSERT_TRUE(activate_batch({ "arm" }));
  EXPECT_TRUE(deactivate_batch({}));
  EXPECT_FALSE(deactivate_batch({ "missing", "arm" }));
  EXPECT_FALSE(deactivate_batch({ "arm", "arm" }));
  EXPECT_EQ(calls, 1);
  EXPECT_TRUE(resources().command_interface_is_claimed("drive/position"));
  ASSERT_TRUE(deactivate_batch({ "arm" }));
  EXPECT_EQ(calls, 2);
}

TEST_F(ControlLoopTest, BatchUsesProviderFirstOrderAndReversesItToStop)
{
  add_hardware("drive");
  add_probe("motor");
  auto& arm = add_probe("arm");
  arm.commands = { controller_interface::interface_configuration_type::INDIVIDUAL, { "motor/target" } };
  auto& planner = add_probe("planner");
  planner.commands = { controller_interface::interface_configuration_type::INDIVIDUAL, { "arm/target" } };
  ASSERT_NO_FATAL_FAILURE(prepare_interfaces());
  ASSERT_TRUE(register_references());
  const std::vector<std::string> chain{ "motor", "arm", "planner" };
  ASSERT_TRUE(activate_batch(chain));
  EXPECT_TRUE(resources().command_interface_is_claimed("motor/target"));
  EXPECT_TRUE(resources().command_interface_is_claimed("arm/target"));
  ASSERT_TRUE(deactivate_batch(chain));
  for(const auto& name : chain)
  {
    EXPECT_FALSE(info(name).has_assigned_interfaces());
    EXPECT_FALSE(resources().command_interface_is_available(name + "/target"));
  }
  check_claims(false);
}

TEST_F(ControlLoopTest, BatchActivationRollsBackOnlyNewTransitionsAndRestoresPreparedLoans)
{
  add_hardware("drive");
  add_probe("motor");
  auto& arm = add_probe("arm");
  arm.commands = { controller_interface::interface_configuration_type::INDIVIDUAL, { "motor/target" } };
  auto& other = add_probe("other");
  other.commands = { controller_interface::interface_configuration_type::INDIVIDUAL, { "drive/position" } };
  ASSERT_NO_FATAL_FAILURE(add_feedback_controller());
  ASSERT_NO_FATAL_FAILURE(prepare_interfaces());
  ASSERT_TRUE(register_references());
  ASSERT_TRUE(activate("feedback"));
  ASSERT_TRUE(assign_interfaces("motor"));
  const auto prepared = info("motor").command_interfaces;
  ASSERT_FALSE(activate_batch({ "motor", "feedback", "arm", "other" }));
  EXPECT_EQ(controller("feedback").get_state().id(), lifecycle_msgs::msg::State::PRIMARY_STATE_ACTIVE);
  EXPECT_EQ(controller("motor").get_state().id(), lifecycle_msgs::msg::State::PRIMARY_STATE_INACTIVE);
  EXPECT_EQ(info("motor").command_interfaces, prepared);
  EXPECT_FALSE(resources().command_interface_is_available("motor/target"));
  EXPECT_FALSE(info("arm").has_assigned_interfaces());
  EXPECT_FALSE(info("other").has_assigned_interfaces());
  check_claims(true);
  release_interfaces("motor");
  ASSERT_TRUE(deactivate("feedback"));
}

TEST_F(ControlLoopTest, BatchStopRestoresOriginalLoansInProviderFirstOrder)
{
  add_hardware("drive");
  add_probe("motor");
  auto& arm = add_probe("arm");
  arm.commands = { controller_interface::interface_configuration_type::INDIVIDUAL, { "motor/target" } };
  auto& guard = add_probe("guard");
  guard.commands = { controller_interface::interface_configuration_type::NONE };
  ASSERT_NO_FATAL_FAILURE(add_feedback_controller());
  ASSERT_NO_FATAL_FAILURE(prepare_interfaces());
  ASSERT_TRUE(register_references());
  ASSERT_TRUE(activate_batch({ "motor", "arm" }));
  const auto commands = info("motor").command_interfaces;
  // The new reference must not be added to the motor's original ALL selection on rollback.
  ASSERT_TRUE(activate("guard"));
  const std::vector<std::string> names{ "guard", "motor", "feedback", "arm" };
  {
    auto loan = resources().claim_command_interface("guard/target");
    ASSERT_FALSE(deactivate_batch(names));
    EXPECT_TRUE(resources().command_interface_is_claimed("guard/target"));
    EXPECT_EQ(info("motor").command_interfaces, commands);
    EXPECT_TRUE(resources().command_interface_is_claimed("motor/target"));
    EXPECT_TRUE(resources().command_interface_is_available("arm/target"));
    EXPECT_EQ(controller("feedback").get_state().id(), lifecycle_msgs::msg::State::PRIMARY_STATE_INACTIVE);
  }
  ASSERT_TRUE(deactivate_batch(names));
  check_claims(false);
}

TEST_F(ControlLoopTest, BatchRollbackPreservesAnEmptyAllSelection)
{
  auto& observer = add_probe("observer");
  auto& guard = add_probe("guard");
  guard.commands = { controller_interface::interface_configuration_type::NONE };
  ASSERT_NO_FATAL_FAILURE(prepare_interfaces());
  ASSERT_TRUE(register_references());
  ASSERT_TRUE(activate("observer"));
  ASSERT_FALSE(info("observer").has_assigned_interfaces());
  ASSERT_TRUE(activate("guard"));
  {
    auto loan = resources().claim_command_interface("guard/target");
    EXPECT_FALSE(deactivate_batch({ "guard", "observer" }));
    EXPECT_EQ(observer.get_state().id(), lifecycle_msgs::msg::State::PRIMARY_STATE_ACTIVE);
    EXPECT_FALSE(info("observer").has_assigned_interfaces());
    EXPECT_TRUE(resources().command_interface_is_available("observer/target"));
  }
  ASSERT_TRUE(deactivate_batch({ "guard", "observer" }));
}

TEST_F(ControlLoopTest, FailedRollbackContinuesRestoringIndependentControllers)
{
  add_hardware("drive");
  auto& arm = add_probe("arm");
  auto& leg = add_probe("leg");
  arm.commands = { controller_interface::interface_configuration_type::INDIVIDUAL, { "drive/position" } };
  leg.commands = { controller_interface::interface_configuration_type::INDIVIDUAL, { "drive/velocity" } };
  ASSERT_NO_FATAL_FAILURE(add_feedback_controller());
  ASSERT_NO_FATAL_FAILURE(prepare_interfaces());
  ASSERT_TRUE(register_references());
  const std::vector<std::string> names{ "arm", "leg", "feedback" };
  ASSERT_TRUE(activate_batch(names));
  leg.get_node()->register_on_activate(
      [](const rclcpp_lifecycle::State&) { return controller_interface::CallbackReturn::FAILURE; });
  {
    auto loan = resources().claim_command_interface("arm/target");
    ASSERT_FALSE(deactivate_batch(names));
    EXPECT_EQ(leg.get_state().id(), lifecycle_msgs::msg::State::PRIMARY_STATE_INACTIVE);
    EXPECT_FALSE(resources().command_interface_is_claimed("drive/velocity"));
    EXPECT_FALSE(info("leg").has_assigned_interfaces());
    EXPECT_EQ(controller("feedback").get_state().id(), lifecycle_msgs::msg::State::PRIMARY_STATE_ACTIVE);
  }
  ASSERT_TRUE(deactivate_batch(names));
}

TEST_F(ControlLoopTest, ManagesOneControllerWithoutChangingItsPeer)
{
  add_hardware("drive");
  auto& arm = add_probe("arm");
  auto& leg = add_probe("leg");
  arm.commands = { controller_interface::interface_configuration_type::INDIVIDUAL, { "drive/position" } };
  leg.commands = { controller_interface::interface_configuration_type::INDIVIDUAL, { "drive/velocity" } };
  ASSERT_NO_FATAL_FAILURE(prepare_interfaces());

  ASSERT_TRUE(register_references("arm"));
  ASSERT_TRUE(assign_interfaces("arm"));
  EXPECT_FALSE(resources().command_interface_exists("leg/target"));
  EXPECT_FALSE(resources().command_interface_is_claimed("drive/velocity"));
  ASSERT_TRUE(register_references("leg"));
  ASSERT_TRUE(assign_interfaces("leg"));
  ASSERT_TRUE(register_references("arm"));
  ASSERT_TRUE(assign_interfaces("arm"));
  EXPECT_EQ(arm.exports, 1);
  check_claims(true);

  release_interfaces("arm");
  release_interfaces("arm");
  EXPECT_FALSE(info("arm").has_assigned_interfaces());
  EXPECT_TRUE(arm.assigned_commands().empty());
  EXPECT_TRUE(arm.assigned_states().empty());
  EXPECT_FALSE(resources().command_interface_is_claimed("drive/position"));
  EXPECT_TRUE(resources().command_interface_exists("arm/target"));
  ASSERT_TRUE(unregister_references("arm"));
  EXPECT_TRUE(unregister_references("arm"));
  EXPECT_FALSE(resources().command_interface_exists("arm/target"));
  EXPECT_FALSE(arm.is_in_chained_mode());
  EXPECT_TRUE(resources().command_interface_exists("leg/target"));
  EXPECT_TRUE(leg.is_in_chained_mode());
  EXPECT_TRUE(resources().command_interface_is_claimed("drive/velocity"));
  EXPECT_EQ(leg.assigned_commands().size(), 1u);
  EXPECT_EQ(leg.assigned_states().size(), 2u);
  release_interfaces("leg");
}

TEST_F(ControlLoopTest, FailedBatchKeepsPreviouslyRegisteredReferences)
{
  add_hardware("drive");
  auto& arm = add_probe("arm");
  auto& base = add_probe("base");
  auto& drive = add_probe("drive");
  drive.reference_name = "position";
  ASSERT_NO_FATAL_FAILURE(prepare_interfaces());
  ASSERT_TRUE(register_references("arm"));
  ASSERT_FALSE(register_references());
  EXPECT_TRUE(arm.is_in_chained_mode());
  EXPECT_TRUE(resources().command_interface_exists("arm/target"));
  EXPECT_EQ(info("arm").reference_interfaces, std::vector<std::string>{ "arm/target" });
  EXPECT_FALSE(resources().command_interface_exists("base/target"));
  EXPECT_FALSE(base.is_in_chained_mode());
  EXPECT_FALSE(drive.is_in_chained_mode());

  drive.reference_name = "target";
  ASSERT_TRUE(register_references());
  EXPECT_EQ(arm.exports, 1);
  EXPECT_EQ(base.exports, 2);
  EXPECT_TRUE(resources().command_interface_exists("drive/target"));
}

TEST_F(ControlLoopTest, FailedBatchKeepsPreviouslyAssignedCommandsAndSharedFeedback)
{
  add_hardware("drive");
  auto& arm = add_probe("arm");
  auto& base = add_probe("base");
  ASSERT_NO_FATAL_FAILURE(add_feedback_controller());
  auto& leg = add_probe("leg");
  arm.commands = { controller_interface::interface_configuration_type::INDIVIDUAL, { "drive/position" } };
  base.commands = { controller_interface::interface_configuration_type::INDIVIDUAL, { "drive/velocity" } };
  leg.commands = arm.commands;
  ASSERT_NO_FATAL_FAILURE(prepare_interfaces());
  ASSERT_TRUE(assign_interfaces("arm"));
  ASSERT_TRUE(assign_interfaces("feedback"));
  ASSERT_FALSE(assign_interfaces());
  EXPECT_TRUE(resources().command_interface_is_claimed("drive/position"));
  EXPECT_EQ(arm.assigned_commands().size(), 1u);
  EXPECT_EQ(info("feedback").state_interfaces, resources().available_state_interfaces());
  EXPECT_FALSE(resources().command_interface_is_claimed("drive/velocity"));
  EXPECT_TRUE(base.assigned_commands().empty());
  EXPECT_TRUE(base.assigned_states().empty());
  EXPECT_FALSE(info("base").has_assigned_interfaces());
  EXPECT_FALSE(info("leg").has_assigned_interfaces());

  release_interfaces("arm");
  ASSERT_TRUE(assign_interfaces("leg"));
  EXPECT_TRUE(resources().command_interface_is_claimed("drive/position"));
  release_interfaces("leg");
  release_interfaces("feedback");
}

TEST_F(ControlLoopTest, ClaimedReferenceRemainsRegisteredUntilReturned)
{
  add_hardware("drive");
  auto& arm = add_probe("arm");
  ASSERT_NO_FATAL_FAILURE(prepare_interfaces());
  ASSERT_TRUE(register_references("arm"));
  resources().make_controller_reference_interfaces_available("arm");
  {
    auto loan = resources().claim_command_interface("arm/target");
    EXPECT_FALSE(unregister_references("arm"));
    EXPECT_TRUE(arm.is_in_chained_mode());
    EXPECT_EQ(info("arm").reference_interfaces, std::vector<std::string>{ "arm/target" });
    EXPECT_TRUE(resources().command_interface_is_claimed("arm/target"));
  }
  EXPECT_TRUE(unregister_references("arm"));
  EXPECT_FALSE(resources().command_interface_exists("arm/target"));
}

TEST_F(ControlLoopTest, RollsBackReferenceRegistrationAndPreservesHardwareOnNameCollision)
{
  auto& hardware = add_hardware("drive");
  auto& first = add_probe("arm");
  first.commands = { controller_interface::interface_configuration_type::NONE };
  auto& second = add_probe("drive");
  select_on_start({ "drive", "arm" });
  second.accept_chained_mode = false;
  ASSERT_FALSE(manager.start());
  EXPECT_FALSE(manager.running());
  EXPECT_FALSE(resources().command_interface_exists("arm/target"));
  EXPECT_TRUE(info("arm").reference_interfaces.empty());
  EXPECT_FALSE(first.is_in_chained_mode());
  EXPECT_EQ(second.exports, 0);

  second.accept_chained_mode = true;
  second.reference_name = "position";
  ASSERT_FALSE(manager.start());
  EXPECT_FALSE(first.is_in_chained_mode());
  EXPECT_FALSE(second.is_in_chained_mode());
  EXPECT_FALSE(resources().command_interface_exists("arm/target"));
  EXPECT_TRUE(resources().command_interface_exists("drive/position"));
  EXPECT_EQ(hardware.deactivations, 2);
  EXPECT_TRUE(hardware.reads.empty());

  second.reference_name = "target";
  ASSERT_TRUE(manager.start());
  EXPECT_TRUE(resources().command_interface_is_claimed("drive/position"));
  EXPECT_TRUE(resources().command_interface_is_available("drive/target"));
  EXPECT_EQ(second.assigned_commands().size(), 2u);
  manager.stop();
}

TEST_F(ControlLoopTest, RollsBackEarlierAndPartialClaimsOnConflictOrMissingFeedback)
{
  auto& hardware = add_hardware("drive");
  auto& first = add_probe("first");
  first.commands = { controller_interface::interface_configuration_type::INDIVIDUAL, { "drive/position" } };
  auto& second = add_probe("second");
  select_on_start({ "first", "second" });
  second.commands = { controller_interface::interface_configuration_type::INDIVIDUAL,
                      { "drive/velocity", "drive/position" } };
  ASSERT_FALSE(manager.start());
  EXPECT_FALSE(manager.running());
  EXPECT_TRUE(first.assigned_commands().empty());
  EXPECT_TRUE(first.assigned_states().empty());
  EXPECT_TRUE(info("first").command_interfaces.empty());
  EXPECT_TRUE(info("first").state_interfaces.empty());
  check_claims(false);

  second.commands.names.pop_back();
  second.states = { controller_interface::interface_configuration_type::INDIVIDUAL, { "drive/missing" } };
  ASSERT_FALSE(manager.start());
  EXPECT_EQ(hardware.deactivations, 2);
  EXPECT_TRUE(hardware.reads.empty());
  check_claims(false);

  second.states.names = { "drive/position" };
  ASSERT_TRUE(manager.start());
  EXPECT_TRUE(resources().command_interface_is_claimed("drive/position"));
  EXPECT_TRUE(resources().command_interface_is_claimed("drive/velocity"));
  manager.stop();
  check_claims(false);
}

TEST_F(ControlLoopTest, FailedConfigurationDeactivatesHardwareAndRetriesOnlyUnconfiguredControllers)
{
  robot_config::RobotConfig config{ "moveit", "unitree_g1" };
  config.hardware.plugin = "robot_motion_hardware/MujocoHardware";
  const auto model = robot_model_interface::RobotModelFactory::create(config);
  ASSERT_TRUE(manager.initialize(config, *model));

  auto& arm = controller("left_arm_controller");
  auto& waist = controller("waist_controller");
  int arm_calls = 0;
  int waist_calls = 0;
  arm.get_node()->register_on_configure([&](const rclcpp_lifecycle::State& state) {
    ++arm_calls;
    return arm.on_configure(state);
  });
  waist.get_node()->register_on_configure([&](const rclcpp_lifecycle::State& state) {
    return ++waist_calls == 1 ? controller_interface::CallbackReturn::FAILURE : waist.on_configure(state);
  });

  ASSERT_FALSE(manager.start());
  EXPECT_FALSE(manager.running());
  check_hardware_inactive();
  EXPECT_EQ(arm.get_state().id(), lifecycle_msgs::msg::State::PRIMARY_STATE_INACTIVE);
  EXPECT_EQ(waist.get_state().id(), lifecycle_msgs::msg::State::PRIMARY_STATE_UNCONFIGURED);
  ASSERT_TRUE(manager.start());
  manager.stop();
  ASSERT_TRUE(manager.start());
  manager.stop();
  check_controllers(false, lifecycle_msgs::msg::State::PRIMARY_STATE_INACTIVE);
  EXPECT_EQ(arm_calls, 1);
  EXPECT_EQ(waist_calls, 2);
}

TEST_F(ControlLoopTest, IncompleteGroupRollsBackInitializationAndAllowsRetry)
{
  // Simulate an incomplete model even though the cached hardware layout still lists the joint.
  class IncompleteModel final : public robot_model_interface::RobotModelInterface
  {
  public:
    IncompleteModel(const robot_config::RobotConfig& config, const std::string& missing) : RobotModelInterface(config)
    {
      urdf_->joints_.erase(missing);
    }
    std::size_t joint_dof() const override
    {
      return 42;
    }
  };

  robot_config::RobotConfig config{ "moveit", "unitree_g1", "unitree_g1" };
  config.hardware.plugin = "robot_motion_hardware/MujocoHardware";
  for(const auto* joint : { "right_hand_index_1_joint", "waist_roll_joint" })
  {
    SCOPED_TRACE(joint);
    const IncompleteModel partial(config, joint);
    EXPECT_FALSE(manager.initialize(config, partial));
    check_initialization_rolled_back();
  }
  const auto complete = robot_model_interface::RobotModelFactory::create(config);
  ASSERT_TRUE(manager.initialize(config, *complete));
  check_controllers(true, lifecycle_msgs::msg::State::PRIMARY_STATE_UNCONFIGURED);
}

TEST_F(ControlLoopTest, UpdatesActiveChainBeforeWritingEachFrameWithTheSameTimeAndPeriod)
{
  auto& drive = add_hardware("drive");
  auto& motor = add_probe("motor");
  auto& arm = add_probe("arm");
  auto& planner = add_probe("planner");
  auto& standby = add_probe("standby");
  motor.commands = { controller_interface::interface_configuration_type::INDIVIDUAL, { "drive/position" } };
  arm.commands = { controller_interface::interface_configuration_type::INDIVIDUAL, { "motor/target" } };
  planner.commands = { controller_interface::interface_configuration_type::INDIVIDUAL, { "arm/target" } };
  select_on_start({ "planner", "arm", "motor" });  // Startup must resolve the chain before the first update.

  std::vector<Sample> updates;
  int standby_calls = 0;
  planner.on_update = [&](const auto& time, const auto& period) {
    updates.push_back({ time, period });
    planner.write_command(static_cast<double>(drive.reads.size()));
    return controller_interface::return_type::OK;
  };
  arm.on_update = [&](const auto& time, const auto& period) {
    updates.push_back({ time, period });
    arm.write_command(arm.reference() * 2.0);
    return controller_interface::return_type::OK;
  };
  motor.on_update = [&](const auto& time, const auto& period) {
    updates.push_back({ time, period });
    motor.write_command(motor.reference() + 1.0);
    return controller_interface::return_type::OK;
  };
  standby.on_update = [&](const auto&, const auto&) {
    ++standby_calls;
    return controller_interface::return_type::ERROR;
  };

  drive.fail_read = 4;
  ASSERT_NO_FATAL_FAILURE(run_until_failure());
  EXPECT_EQ(standby_calls, 0);
  EXPECT_EQ(drive.written_positions, (std::vector<double>{ 3.0, 5.0, 7.0 }));
  ASSERT_EQ(drive.reads.size(), 4u);
  ASSERT_EQ(drive.writes.size(), 3u);
  ASSERT_EQ(updates.size(), 9u);
  for(std::size_t i = 0; i < updates.size(); ++i)
  {
    EXPECT_EQ(updates[i].time, drive.reads[i / 3].time);
    EXPECT_EQ(updates[i].period, drive.reads[i / 3].period);
    EXPECT_EQ(updates[i].time, drive.writes[i / 3].time);
    EXPECT_EQ(updates[i].period, drive.writes[i / 3].period);
  }
  EXPECT_TRUE(active_controllers().empty());
}

TEST_F(ControlLoopTest, FailedUpdateSkipsRemainingControllersAndPartialWriteAcrossRestarts)
{
  auto& drive = add_hardware("drive");
  auto& last = add_probe("last");
  auto& failing = add_probe("failing");
  auto& first = add_probe("first");
  last.commands = { controller_interface::interface_configuration_type::NONE };
  failing.commands = { controller_interface::interface_configuration_type::NONE };
  first.commands = { controller_interface::interface_configuration_type::INDIVIDUAL, { "drive/position" } };
  select_on_start({ "last", "failing", "first" });
  int last_calls = 0;
  first.on_update = [&](const auto&, const auto&) {
    first.write_command(42.0);
    return controller_interface::return_type::OK;
  };
  last.on_update = [&](const auto&, const auto&) {
    ++last_calls;
    return controller_interface::return_type::OK;
  };
  for(int attempt = 1; attempt <= 3; ++attempt)
  {
    drive.target_position = 0.0;
    failing.on_update = [attempt](const auto&, const auto&) {
      if(attempt == 2)
      {
        throw std::runtime_error("Test update exception");
      }
      if(attempt == 3)
      {
        throw 42;
      }
      return controller_interface::return_type::ERROR;
    };
    ASSERT_NO_FATAL_FAILURE(run_until_failure());
    EXPECT_EQ(drive.reads.size(), static_cast<std::size_t>(attempt));
    EXPECT_EQ(drive.target_position, 42.0);
    EXPECT_EQ(last_calls, 0);
    EXPECT_TRUE(drive.writes.empty());
    EXPECT_EQ(drive.deactivations, attempt);
    EXPECT_TRUE(active_controllers().empty());
    EXPECT_EQ(failing.get_state().id(), lifecycle_msgs::msg::State::PRIMARY_STATE_INACTIVE);
    check_claims(false);
  }
}

TEST_F(ControlLoopTest, ReadFailureSkipsWritingAndStopsOtherHardware)
{
  auto& sensor = add_hardware("sensor");
  auto& drive = add_hardware("drive");
  auto& probe = add_probe("probe");
  select_on_start({ "probe" });
  sensor.fail_read = 1;
  ASSERT_NO_FATAL_FAILURE(run_until_failure());
  EXPECT_TRUE(active_controllers().empty());
  EXPECT_EQ(probe.get_state().id(), lifecycle_msgs::msg::State::PRIMARY_STATE_INACTIVE);
  EXPECT_FALSE(info("probe").has_assigned_interfaces());
  EXPECT_FALSE(resources().command_interface_is_available("probe/target"));
  EXPECT_EQ(sensor.errors, 1);
  EXPECT_EQ(drive.reads.size(), 1u);
  EXPECT_TRUE(drive.writes.empty());
  EXPECT_EQ(drive.deactivations, 1);
}

TEST_F(ControlLoopTest, WriteFailureStopsOtherHardwareWithoutRetry)
{
  auto& drive = add_hardware("drive");
  auto& sensor = add_hardware("sensor");
  drive.fail_write = 1;
  ASSERT_NO_FATAL_FAILURE(run_until_failure());
  EXPECT_EQ(drive.errors, 1);
  EXPECT_EQ(sensor.reads.size(), 1u);
  EXPECT_EQ(sensor.writes.size(), 1u);
  EXPECT_EQ(sensor.deactivations, 1);
}

TEST_F(ControlLoopTest, WriteFailureStopsAfterMeasuredSteadyClockCycles)
{
  auto& drive = add_hardware("drive");
  drive.first_read_delay = std::chrono::milliseconds(8);
  drive.fail_write = 3;
  ASSERT_NO_FATAL_FAILURE(run_until_failure());
  ASSERT_EQ(drive.reads.size(), 3u);
  ASSERT_EQ(drive.writes.size(), 3u);
  EXPECT_EQ(drive.errors, 1);
  EXPECT_EQ(drive.reads.front().period.nanoseconds(), 2000000);
  EXPECT_GE(drive.reads[1].period.nanoseconds(), 8000000);
  for(std::size_t i = 0; i < drive.reads.size(); ++i)
  {
    const auto& sample = drive.reads[i];
    EXPECT_EQ(sample.time.get_clock_type(), RCL_STEADY_TIME);
    EXPECT_EQ(sample.time, drive.writes[i].time);
    EXPECT_EQ(sample.period, drive.writes[i].period);
    if(i > 0)
    {
      EXPECT_EQ(sample.period, sample.time - drive.reads[i - 1].time);
    }
  }
}

TEST_F(ControlLoopTest, ThrownExceptionDeactivatesHardwareAndAllowsRestart)
{
  auto& drive = add_hardware("drive");
  auto& probe = add_probe("probe");
  select_on_start({ "probe" });
  drive.throw_on_read = true;
  ASSERT_NO_FATAL_FAILURE(run_until_failure());
  EXPECT_TRUE(active_controllers().empty());
  EXPECT_EQ(drive.deactivations, 1);
  EXPECT_TRUE(drive.writes.empty());
  EXPECT_TRUE(probe.assigned_commands().empty());
  EXPECT_TRUE(probe.assigned_states().empty());
  check_claims(false);
  drive.throw_on_read = false;
  drive.fail_write = 1;
  ASSERT_NO_FATAL_FAILURE(run_until_failure());
  EXPECT_TRUE(active_controllers().empty());
  EXPECT_EQ(probe.get_state().id(), lifecycle_msgs::msg::State::PRIMARY_STATE_INACTIVE);
  ASSERT_EQ(drive.writes.size(), 1u);
  EXPECT_TRUE(probe.assigned_commands().empty());
  EXPECT_TRUE(probe.assigned_states().empty());
  EXPECT_EQ(drive.writes.front().period.nanoseconds(), 2000000);
}
}  // namespace robot_controller_manager
