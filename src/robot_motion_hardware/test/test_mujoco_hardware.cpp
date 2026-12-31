#include <robot_motion_hardware/hardware_description.hpp>
#include <robot_motion_hardware/imu_publisher.hpp>
#include <robot_mujoco_hardware/mujoco_hardware.hpp>
#include <robot_mujoco_hardware/mujoco_simulation_interface.hpp>
#include <robot_mujoco_hardware/mujoco_state_publisher.hpp>
#include <robot_mujoco_interfaces/srv/move_support.hpp>
#include <robot_mujoco_model/mujoco_model.hpp>

#include <gtest/gtest.h>
#include <hardware_interface/component_parser.hpp>
#include <hardware_interface/resource_manager.hpp>
#include <hardware_interface/types/hardware_interface_return_values.hpp>
#include <lifecycle_msgs/msg/state.hpp>
#include <rclcpp/rclcpp.hpp>
#include <std_srvs/srv/trigger.hpp>

#include <algorithm>
#include <chrono>
#include <cmath>
#include <limits>
#include <thread>

namespace
{
namespace hw = hardware_interface;
using robot_model_interface::BaseType;
using robot_model_interface::RobotModelFactory;
using namespace std::chrono_literals;

const rclcpp::Duration period(2ms);
const rclcpp::Time start(0, 0, RCL_ROS_TIME);
const robot_config::HardwareConfig mujoco_config{ "robot_motion_hardware/MujocoHardware" };

class MujocoHardware : public testing::Test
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
};

TEST_F(MujocoHardware, GeneratesDescriptionWithoutLoadingTheConfiguredPlugin)
{
  const auto robot = RobotModelFactory::create({ "moveit", "unitree_g1" });
  const robot_config::HardwareConfig config{ "example/Device" };
  const auto xml = robot_motion_hardware::generate_hardware_description(*robot, config);
  const auto systems = hardware_interface::parse_control_resources_from_urdf(xml);
  ASSERT_EQ(systems.size(), 1u);
  const auto& system = systems.front();
  EXPECT_EQ(system.name, "Device");
  EXPECT_EQ(system.hardware_class_type, config.plugin);
  EXPECT_EQ(system.hardware_parameters.size(), 1u);
  EXPECT_EQ(system.hardware_parameters.at("source_path"), robot->description().source_path.string());
  EXPECT_EQ(system.joints.size(), robot->joint_dof());
  EXPECT_EQ(robot->description().urdf_xml.find("<ros2_control"), std::string::npos);

  EXPECT_THROW(robot_motion_hardware::generate_hardware_description(*robot, {}), std::invalid_argument);
}

TEST_F(MujocoHardware, CreatesImusOnlyWhenInitializingHardware)
{
  auto config = mujoco_config;
  config.imu_frames = { "imu_in_torso", "imu_in_pelvis" };
  const auto robot = RobotModelFactory::create({ "moveit", "unitree_g1" });
  const auto xml = robot_motion_hardware::generate_hardware_description(*robot, config);
  auto systems = hw::parse_control_resources_from_urdf(xml);
  ASSERT_EQ(systems.size(), 1u);
  auto& info = systems.front();
  EXPECT_EQ(info.hardware_parameters.at("imu_frames"), "imu_in_torso imu_in_pelvis");
  EXPECT_DOUBLE_EQ(std::stod(info.hardware_parameters.at("imu_rate")), 200.0);
  robot_motion_hardware::MujocoHardware hardware;
  ASSERT_EQ(hardware.on_init(info), hw::CallbackReturn::SUCCESS);

  info.hardware_parameters["imu_rate"] = "501";
  robot_motion_hardware::MujocoHardware too_fast;
  EXPECT_EQ(too_fast.on_init(info), hw::CallbackReturn::ERROR);
  info.hardware_parameters.erase("imu_rate");
  info.hardware_parameters["imu_frames"] = "missing_imu";
  robot_motion_hardware::MujocoHardware invalid;
  EXPECT_EQ(invalid.on_init(info), hw::CallbackReturn::ERROR);
}

bool take_imu(rclcpp::Subscription<sensor_msgs::msg::Imu>& subscription, sensor_msgs::msg::Imu& sample)
{
  rclcpp::MessageInfo info;
  const auto deadline = std::chrono::steady_clock::now() + 2s;
  do
  {
    if(subscription.take(sample, info))
    {
      return true;
    }
    std::this_thread::sleep_for(1ms);
  } while(std::chrono::steady_clock::now() < deadline);
  return false;
}

TEST_F(MujocoHardware, IndependentImuPublisherWaitsForFreshMeasurements)
{
  robot_motion_hardware::ImuPublisher publisher({ "test_sensor" });
  publisher.start();
  rclcpp::Node node("imu_receiver");
  auto sub = node.create_subscription<sensor_msgs::msg::Imu>(
      "/imu/test_sensor/data", rclcpp::SensorDataQoS().keep_last(1), [](const sensor_msgs::msg::Imu&) {});
  const auto deadline = std::chrono::steady_clock::now() + 2s;
  while(sub->get_publisher_count() == 0 && std::chrono::steady_clock::now() < deadline)
  {
    std::this_thread::sleep_for(5ms);
  }
  ASSERT_EQ(sub->get_publisher_count(), 1u);
  for(int i = 1; i <= 4; ++i)
  {
    auto& sample = publisher.write_buffer().front();
    sample.header.stamp.sec = i;
    sample.angular_velocity.y = i * 0.5;
    publisher.publish();
    sensor_msgs::msg::Imu received;
    ASSERT_TRUE(take_imu(*sub, received));
    EXPECT_EQ(received.header.frame_id, "test_sensor");
    EXPECT_EQ(received.header.stamp.sec, i);
    EXPECT_DOUBLE_EQ(received.angular_velocity.y, i * 0.5);
    std::this_thread::sleep_for(10ms);
    rclcpp::MessageInfo info;
    EXPECT_FALSE(sub->take(received, info));
  }
  publisher.stop();
}

TEST_F(MujocoHardware, PublishesSeparateImuTopicsWithoutControlReads)
{
  auto config = mujoco_config;
  config.imu_frames = { "imu_in_torso", "imu_in_pelvis" };
  const auto robot = RobotModelFactory::create({ "moveit", "unitree_g1", "none", BaseType::kFixed });
  const auto xml = robot_motion_hardware::generate_hardware_description(*robot, config);
  const auto systems = hw::parse_control_resources_from_urdf(xml);
  ASSERT_EQ(systems.size(), 1u);
  robot_motion_hardware::MujocoHardware hardware;
  ASSERT_EQ(hardware.on_init(systems.front()), hw::CallbackReturn::SUCCESS);
  EXPECT_EQ(hardware.export_state_interfaces().size(), 3 * robot->joint_dof());
  rclcpp::Node node("imu_test_receiver");
  const auto subscribe = [&](const std::string& frame) {
    return node.create_subscription<sensor_msgs::msg::Imu>(
        "/imu/" + frame + "/data", rclcpp::SensorDataQoS().keep_last(1), [](const sensor_msgs::msg::Imu&) {});
  };
  auto torso = subscribe("imu_in_torso");
  auto pelvis = subscribe("imu_in_pelvis");
  auto commands = hardware.export_command_interfaces();
  const auto yaw = std::find_if(commands.begin(), commands.end(), [](const auto& command) {
    return command.get_name() == "waist_yaw_joint/effort";
  });
  ASSERT_NE(yaw, commands.end());
  const rclcpp_lifecycle::State previous;
  ASSERT_EQ(hardware.on_configure(previous), hw::CallbackReturn::SUCCESS);
  ASSERT_EQ(hardware.on_activate(previous), hw::CallbackReturn::SUCCESS);
  sensor_msgs::msg::Imu base;
  sensor_msgs::msg::Imu upper;
  ASSERT_TRUE(take_imu(*pelvis, base));
  ASSERT_TRUE(take_imu(*torso, upper));
  EXPECT_EQ(base.header.frame_id, "imu_in_pelvis");
  EXPECT_EQ(upper.header.frame_id, "imu_in_torso");
  EXPECT_NEAR(base.orientation.w, 1.0, 1e-10);
  EXPECT_NEAR(base.linear_acceleration.z, 9.81, 1e-8);
  EXPECT_EQ(base.orientation_covariance[0], 0.0);
  EXPECT_EQ(base.angular_velocity_covariance[0], 0.0);
  EXPECT_EQ(base.linear_acceleration_covariance[0], 0.0);
  // With 2 ms physics steps the first available sample at each 5 ms deadline
  // falls at 6, 10, 16, 20, ... ms. Dropped best-effort messages may skip deadlines.
  auto initial = rclcpp::Time(upper.header.stamp);
  for(int i = 0; i < 12; ++i)
  {
    ASSERT_TRUE(take_imu(*torso, upper));
    const auto stamp = rclcpp::Time(upper.header.stamp);
    EXPECT_GT(stamp, initial);
    const auto remainder = stamp.nanoseconds() % 10000000;
    EXPECT_TRUE(remainder == 0 || remainder == 6000000) << stamp.nanoseconds();
    initial = stamp;
  }
  yaw->set_value(2.0);
  ASSERT_EQ(hardware.write(start, period), hw::return_type::OK);
  const auto deadline = std::chrono::steady_clock::now() + 1s;
  do
  {
    ASSERT_TRUE(take_imu(*torso, upper));
  } while(std::abs(upper.angular_velocity.z) < 0.05 && std::chrono::steady_clock::now() < deadline);
  EXPECT_GT(upper.angular_velocity.z, 0.04);
  EXPECT_GT(upper.orientation.z, 0.0);
  EXPECT_GT(rclcpp::Time(upper.header.stamp), initial);
  ASSERT_TRUE(take_imu(*pelvis, base));
  EXPECT_NEAR(base.angular_velocity.z, 0.0, 1e-10);
  ASSERT_EQ(hardware.on_deactivate(previous), hw::CallbackReturn::SUCCESS);
  rclcpp::MessageInfo info;
  std::this_thread::sleep_for(20ms);
  pelvis->take(base, info);
  std::this_thread::sleep_for(20ms);
  EXPECT_FALSE(pelvis->take(base, info));
  const auto last_stamp = rclcpp::Time(base.header.stamp);
  ASSERT_EQ(hardware.on_activate(previous), hw::CallbackReturn::SUCCESS);
  ASSERT_TRUE(take_imu(*pelvis, base));
  EXPECT_GT(rclcpp::Time(base.header.stamp), last_stamp);
  ASSERT_EQ(hardware.on_deactivate(previous), hw::CallbackReturn::SUCCESS);
}

template <typename Predicate>
bool wait_for_state(hw::ResourceManager& hardware, Predicate ready)
{
  const auto deadline = std::chrono::steady_clock::now() + 1s;
  do
  {
    if(!hardware.read(start, period).ok)
    {
      return false;
    }
    if(ready())
    {
      return true;
    }
    std::this_thread::sleep_for(500us);
  } while(std::chrono::steady_clock::now() < deadline);
  return false;
}

bool take_state(rclcpp::Subscription<robot_mujoco_interfaces::msg::MujocoState>& subscription,
                robot_mujoco_interfaces::msg::MujocoState& frame)
{
  rclcpp::MessageInfo info;
  const auto deadline = std::chrono::steady_clock::now() + 2s;
  do
  {
    if(subscription.take(frame, info))
    {
      return true;
    }
    std::this_thread::sleep_for(2ms);
  } while(std::chrono::steady_clock::now() < deadline);
  return false;
}

TEST_F(MujocoHardware, PublishesOnlyNewFramesWithMatchedSubscribers)
{
  robot_common::TripleBuffer<robot_mujoco_interfaces::msg::MujocoState> frames;
  robot_motion_hardware::MujocoStatePublisher publisher(frames);
  rclcpp::Node viewer("mujoco_state_test_viewer");
  const auto subscribe = [&] {
    return viewer.create_subscription<robot_mujoco_interfaces::msg::MujocoState>(
        "/mujoco/state", rclcpp::QoS(1).best_effort(), [](const robot_mujoco_interfaces::msg::MujocoState&) {});
  };

  frames.write_buffer().sequence = 1;
  frames.publish();
  publisher.start();
  std::this_thread::sleep_for(80ms);
  auto subscription = subscribe();
  robot_mujoco_interfaces::msg::MujocoState frame;
  ASSERT_TRUE(take_state(*subscription, frame));
  EXPECT_EQ(frame.sequence, 1u);  // The unread frame survived the idle period.
  std::this_thread::sleep_for(50ms);
  rclcpp::MessageInfo info;
  EXPECT_FALSE(subscription->take(frame, info));

  subscription.reset();
  std::this_thread::sleep_for(80ms);
  frames.write_buffer().sequence = 2;
  frames.publish();
  std::this_thread::sleep_for(80ms);
  subscription = subscribe();
  ASSERT_TRUE(take_state(*subscription, frame));
  EXPECT_EQ(frame.sequence, 2u);

  publisher.stop();
  frames.write_buffer().sequence = 3;
  frames.publish();
  std::this_thread::sleep_for(50ms);
  EXPECT_FALSE(subscription->take(frame, info));
  publisher.start();
  ASSERT_TRUE(take_state(*subscription, frame));
  EXPECT_EQ(frame.sequence, 3u);
  publisher.stop();
}

// Replay a powered G1 from its reset pose. Only scalar actuators can apply torques.
void step_held_reference(robot_mujoco_model::MujocoModel& scene, const urdf::Model& robot)
{
  const auto& model = scene.model();
  auto& data = scene.data();
  std::vector<double> acceleration(model.nv), torque(model.nv);
  for(int id = 0; id < model.njnt; ++id)
  {
    if(model.jnt_type[id] == mjJNT_FREE) continue;
    const int dof = model.jnt_dofadr[id];
    acceleration[dof] = -1600.0 * data.qpos[model.jnt_qposadr[id]] - 80.0 * data.qvel[dof];
  }
  mj_mulM(&model, &data, torque.data(), acceleration.data());
  for(int id = 0; id < model.njnt; ++id)
  {
    if(model.jnt_type[id] == mjJNT_FREE) continue;
    const int dof = model.jnt_dofadr[id];
    const auto limit = robot.getJoint(mj_id2name(&model, mjOBJ_JOINT, id))->limits->effort;
    data.qfrc_applied[dof] = std::clamp(torque[dof] + data.qfrc_bias[dof], -limit, limit);
  }
  scene.step();
}

TEST_F(MujocoHardware, CapturesCompleteMujocoMessagesIndependentlyOfControlReads)
{
  for(const auto base : { BaseType::kFixed, BaseType::kFloating })
  {
    SCOPED_TRACE(robot_config::to_string(base));
    const auto robot = RobotModelFactory::create({ "moveit", "unitree_g1", "none", base });
    const auto xml = robot_motion_hardware::generate_hardware_description(*robot, mujoco_config);
    const auto systems = hw::parse_control_resources_from_urdf(xml);
    ASSERT_EQ(systems.size(), 1u);
    robot_motion_hardware::MujocoHardware hardware;
    ASSERT_EQ(hardware.on_init(systems.front()), hw::CallbackReturn::SUCCESS);
    EXPECT_EQ(hardware.try_acquire_mujoco_state(), nullptr);

    robot_mujoco_model::MujocoModel reference(robot->world_description());
    const auto& model = reference.model();
    const auto& data = reference.data();
    const auto check_frame = [&](const robot_mujoco_interfaces::msg::MujocoState& frame) {
      EXPECT_DOUBLE_EQ(frame.time, data.time);
      ASSERT_EQ(frame.qpos.size(), static_cast<std::size_t>(model.nq));
      ASSERT_EQ(frame.qvel.size(), static_cast<std::size_t>(model.nv));
      for(std::size_t i = 0; i < frame.qpos.size(); ++i)
      {
        EXPECT_NEAR(frame.qpos[i], data.qpos[i], 1e-11);
      }
      for(std::size_t i = 0; i < frame.qvel.size(); ++i)
      {
        EXPECT_NEAR(frame.qvel[i], data.qvel[i], 1e-10);
      }
    };

    const rclcpp_lifecycle::State previous;
    ASSERT_EQ(hardware.on_configure(previous), hw::CallbackReturn::SUCCESS);
    const auto* initial = hardware.try_acquire_mujoco_state();
    ASSERT_NE(initial, nullptr);
    check_frame(*initial);
    auto sequence = initial->sequence;
    EXPECT_EQ(hardware.try_acquire_mujoco_state(), nullptr);

    rclcpp::Node viewer("mujoco_state_test_viewer");
    for(int activation = 0; activation < 2; ++activation)
    {
      if(activation != 0)
      {
        reference.reset();
        ASSERT_EQ(hardware.on_configure(previous), hw::CallbackReturn::SUCCESS);
        const auto* reset = hardware.try_acquire_mujoco_state();
        ASSERT_NE(reset, nullptr);
        sequence = reset->sequence;
      }
      auto subscription = viewer.create_subscription<robot_mujoco_interfaces::msg::MujocoState>(
          "/mujoco/state", rclcpp::QoS(1).best_effort(), [](const robot_mujoco_interfaces::msg::MujocoState&) {});
      ASSERT_EQ(hardware.on_activate(previous), hw::CallbackReturn::SUCCESS);
      EXPECT_EQ(hardware.try_acquire_mujoco_state(), nullptr);
      robot_mujoco_interfaces::msg::MujocoState frame;
      ASSERT_TRUE(take_state(*subscription, frame));
      ASSERT_EQ(hardware.on_deactivate(previous), hw::CallbackReturn::SUCCESS);
      ASSERT_GT(frame.sequence, sequence);
      // A slow consumer can skip steps. Replay exactly up to the acquired frame.
      while(sequence < frame.sequence)
      {
        step_held_reference(reference, robot->urdf_model());
        ++sequence;
      }
      check_frame(frame);
    }
  }
}

TEST_F(MujocoHardware, AdvancesWithoutWritesAndMatchesDirectMuJoCoForEveryJoint)
{
  for(const auto base : { BaseType::kFixed, BaseType::kFloating })
  {
    for(const std::string tool : { "none", "unitree_g1", "unitree_g1_rubber" })
    {
      SCOPED_TRACE(tool + " / " + robot_config::to_string(base));
      const auto robot = RobotModelFactory::create({ tool == "none" ? "moveit" : "curobo", "unitree_g1", tool, base });
      robot_mujoco_model::MujocoModel reference(robot->world_description());
      const auto& m = reference.model();
      auto& d = reference.data();
      const auto xml = robot_motion_hardware::generate_hardware_description(*robot, mujoco_config);
      hw::ResourceManager hardware(xml, true, true);
      ASSERT_EQ(hardware.command_interface_keys().size(), 5 * robot->joint_dof());
      ASSERT_EQ(hardware.state_interface_keys().size(), 3 * robot->joint_dof());
      EXPECT_FALSE(hardware.command_interface_exists("world_joint/effort"));
      EXPECT_FALSE(hardware.command_interface_exists("base_fixed/effort"));

      // Match the acquired frame by replaying the held pose, allowing skipped steps.
      const auto elbow = hardware.claim_state_interface("left_elbow_joint/velocity");
      ASSERT_TRUE(wait_for_state(hardware, [&] { return elbow.get_value() != 0.0; }));
      const int elbow_id = mj_name2id(&m, mjOBJ_JOINT, "left_elbow_joint");
      ASSERT_GE(elbow_id, 0);
      const auto dof = m.jnt_dofadr[elbow_id];
      for(int i = 0; i < 1000 && d.qvel[dof] != elbow.get_value(); ++i)
      {
        step_held_reference(reference, robot->urdf_model());
      }
      ASSERT_DOUBLE_EQ(d.qvel[dof], elbow.get_value());

      std::vector<hw::LoanedCommandInterface> commands;
      for(int id = 0; id < m.njnt; ++id)
      {
        if(m.jnt_type[id] == mjJNT_FREE)
        {
          continue;
        }
        const std::string name = mj_id2name(&m, mjOBJ_JOINT, id);
        SCOPED_TRACE(name);
        EXPECT_NEAR(hardware.claim_state_interface(name + "/position").get_value(), d.qpos[m.jnt_qposadr[id]], 1e-11);
        EXPECT_NEAR(hardware.claim_state_interface(name + "/velocity").get_value(), d.qvel[m.jnt_dofadr[id]], 1e-10);
        commands.emplace_back(hardware.claim_command_interface(name + "/effort")).set_value((id + 1) * 0.003);
      }
      ASSERT_TRUE(hardware.write(start, period).ok);
      const auto effort = hardware.claim_state_interface("left_elbow_joint/effort");
      const auto expected = (elbow_id + 1) * 0.003;
      ASSERT_TRUE(wait_for_state(hardware, [&] { return effort.get_value() == expected; }));
      for(int id = 0; id < m.njnt; ++id)
      {
        if(m.jnt_type[id] == mjJNT_FREE)
        {
          continue;
        }
        const std::string name = mj_id2name(&m, mjOBJ_JOINT, id);
        EXPECT_DOUBLE_EQ(hardware.claim_state_interface(name + "/effort").get_value(), (id + 1) * 0.003) << name;
      }
    }
  }
}

class SupportClient
{
public:
  bool trigger(const std::string& name)
  {
    return call<std_srvs::srv::Trigger>(name, std::make_shared<std_srvs::srv::Trigger::Request>());
  }

  bool move(double height)
  {
    auto target = std::make_shared<robot_mujoco_interfaces::srv::MoveSupport::Request>();
    target->height = height;
    return call<robot_mujoco_interfaces::srv::MoveSupport>("/mujoco/support/move", target);
  }

private:
  template <typename Service>
  bool call(const std::string& name, const std::shared_ptr<typename Service::Request>& request)
  {
    auto client = node_->create_client<Service>(name);
    if(!client->wait_for_service(2s))
    {
      ADD_FAILURE() << "Unavailable service " << name;
      return false;
    }
    auto future = client->async_send_request(request);
    if(rclcpp::spin_until_future_complete(node_, future, 2s) != rclcpp::FutureReturnCode::SUCCESS)
    {
      ADD_FAILURE() << "No reply from " << name;
      return false;
    }
    return future.get()->success;
  }

  std::shared_ptr<rclcpp::Node> node_{ std::make_shared<rclcpp::Node>("support_test_client") };
};

TEST_F(MujocoHardware, SuspendsDuringPassiveStartupAndPreservesHeightAcrossReactivation)
{
  const auto robot = RobotModelFactory::create({ "moveit", "unitree_g1", "none", BaseType::kFloating });
  auto config = mujoco_config;
  config.power_on_delay = 0.8;
  auto& support = config.virtual_support;
  support.enabled = true;
  support.initial_lift_height = 0.08;
  support.max_lift_speed = 0.2;
  support.max_force = 800.0;
  support.max_torque = 120.0;
  const auto xml = robot_motion_hardware::generate_hardware_description(*robot, config);
  const auto systems = hw::parse_control_resources_from_urdf(xml);
  ASSERT_EQ(systems.size(), 1u);
  const auto& params = systems.front().hardware_parameters;
  EXPECT_EQ(params.at("virtual_support.enabled"), "true");
  EXPECT_EQ(params.at("virtual_support.body"), "pelvis");
  EXPECT_DOUBLE_EQ(std::stod(params.at("virtual_support.initial_lift_height")), support.initial_lift_height);
  EXPECT_DOUBLE_EQ(std::stod(params.at("virtual_support.max_force")), 800.0);
  EXPECT_DOUBLE_EQ(std::stod(params.at("virtual_support.max_torque")), 120.0);

  robot_motion_hardware::MujocoHardware hardware;
  ASSERT_EQ(hardware.on_init(systems.front()), hw::CallbackReturn::SUCCESS);
  const rclcpp_lifecycle::State previous;
  ASSERT_EQ(hardware.on_configure(previous), hw::CallbackReturn::SUCCESS);
  ASSERT_EQ(hardware.on_activate(previous), hw::CallbackReturn::SUCCESS);
  ASSERT_EQ(hardware.on_deactivate(previous), hw::CallbackReturn::SUCCESS);
  const auto* frame = hardware.try_acquire_mujoco_state();
  ASSERT_NE(frame, nullptr);
  ASSERT_GE(frame->time, config.power_on_delay);
  ASSERT_EQ(frame->qpos.size(), 36u);
  EXPECT_NEAR(frame->qpos[2], support.initial_lift_height, 0.01);
  const double time = frame->time;

  ASSERT_EQ(hardware.on_activate(previous), hw::CallbackReturn::SUCCESS);
  std::this_thread::sleep_for(500ms);
  ASSERT_EQ(hardware.on_deactivate(previous), hw::CallbackReturn::SUCCESS);
  frame = hardware.try_acquire_mujoco_state();
  ASSERT_NE(frame, nullptr);
  EXPECT_GT(frame->time, time);
  EXPECT_NEAR(frame->qpos[2], support.initial_lift_height, 0.01);
  ASSERT_EQ(hardware.on_cleanup(previous), hw::CallbackReturn::SUCCESS);
  ASSERT_EQ(hardware.on_configure(previous), hw::CallbackReturn::SUCCESS);
  ASSERT_EQ(hardware.on_activate(previous), hw::CallbackReturn::SUCCESS);
  ASSERT_EQ(hardware.on_deactivate(previous), hw::CallbackReturn::SUCCESS);
  frame = hardware.try_acquire_mujoco_state();
  ASSERT_NE(frame, nullptr);
  EXPECT_NEAR(frame->qpos[2], support.initial_lift_height, 0.01);
}

TEST_F(MujocoHardware, ControlsSupportWithoutAViewerOrJointCommands)
{
  const auto robot = RobotModelFactory::create({ "moveit", "unitree_g1", "none", BaseType::kFloating });
  auto config = mujoco_config;
  config.power_on_delay = 0.0;
  config.virtual_support.enabled = true;
  config.virtual_support.max_lift_speed = 0.2;
  const auto xml = robot_motion_hardware::generate_hardware_description(*robot, config);
  const auto systems = hw::parse_control_resources_from_urdf(xml);
  ASSERT_EQ(systems.size(), 1u);
  robot_motion_hardware::MujocoHardware hardware;
  ASSERT_EQ(hardware.on_init(systems.front()), hw::CallbackReturn::SUCCESS);
  const rclcpp_lifecycle::State previous;
  ASSERT_EQ(hardware.on_configure(previous), hw::CallbackReturn::SUCCESS);
  ASSERT_EQ(hardware.on_activate(previous), hw::CallbackReturn::SUCCESS);
  SupportClient client;
  ASSERT_TRUE(client.move(0.12));  // Already attached at startup.
  ASSERT_TRUE(client.trigger("/mujoco/support/enable"));  // Preserve the target.
  EXPECT_FALSE(client.move(std::numeric_limits<double>::quiet_NaN()));
  std::this_thread::sleep_for(1s);
  ASSERT_EQ(hardware.on_deactivate(previous), hw::CallbackReturn::SUCCESS);
  const auto* frame = hardware.try_acquire_mujoco_state();
  ASSERT_NE(frame, nullptr);
  EXPECT_NEAR(frame->qpos.at(2), 0.12, 0.01);

  ASSERT_EQ(hardware.on_activate(previous), hw::CallbackReturn::SUCCESS);
  ASSERT_TRUE(client.trigger("/mujoco/support/release"));
  EXPECT_FALSE(client.move(0.06));
  ASSERT_TRUE(client.trigger("/mujoco/support/enable"));
  ASSERT_TRUE(client.move(0.06));
  std::this_thread::sleep_for(700ms);
  ASSERT_EQ(hardware.on_deactivate(previous), hw::CallbackReturn::SUCCESS);
  frame = hardware.try_acquire_mujoco_state();
  ASSERT_NE(frame, nullptr);
  EXPECT_NEAR(frame->qpos.at(2), 0.06, 0.01);
}

TEST_F(MujocoHardware, ClosingSupportServicesUnblocksRequestsWithoutAPhysicsStep)
{
  robot_motion_hardware::MujocoSimulationInterface interface;
  auto node = std::make_shared<rclcpp::Node>("support_shutdown_test_client");
  auto client = node->create_client<std_srvs::srv::Trigger>("/mujoco/support/enable");
  ASSERT_TRUE(client->wait_for_service(2s));
  auto future = client->async_send_request(std::make_shared<std_srvs::srv::Trigger::Request>());
  EXPECT_EQ(rclcpp::spin_until_future_complete(node, future, 50ms), rclcpp::FutureReturnCode::TIMEOUT);
  interface.close();
  ASSERT_EQ(rclcpp::spin_until_future_complete(node, future, 2s), rclcpp::FutureReturnCode::SUCCESS);
  EXPECT_FALSE(future.get()->success);
}

TEST_F(MujocoHardware, RejectsInvalidVirtualSupportBeforeStartingPhysics)
{
  const auto fixed = RobotModelFactory::create({ "moveit", "unitree_g1", "none", BaseType::kFixed });
  auto config = mujoco_config;
  config.virtual_support.enabled = true;
  EXPECT_THROW(robot_motion_hardware::generate_hardware_description(*fixed, config), std::invalid_argument);

  const auto floating = RobotModelFactory::create({ "moveit", "unitree_g1", "none", BaseType::kFloating });
  config.virtual_support.body = "left_ankle_roll_link";
  const auto xml = robot_motion_hardware::generate_hardware_description(*floating, config);
  const auto systems = hw::parse_control_resources_from_urdf(xml);
  ASSERT_EQ(systems.size(), 1u);
  robot_motion_hardware::MujocoHardware hardware;
  EXPECT_EQ(hardware.on_init(systems.front()), hw::CallbackReturn::ERROR);
}

TEST_F(MujocoHardware, PassiveSimulationContinuesIntoPowerOnWithoutReset)
{
  const auto robot = RobotModelFactory::create({ "moveit", "unitree_g1", "none", BaseType::kFixed });
  auto config = mujoco_config;
  config.power_on_delay = 0.4;
  const auto xml = robot_motion_hardware::generate_hardware_description(*robot, config);
  const auto systems = hw::parse_control_resources_from_urdf(xml);
  ASSERT_EQ(systems.size(), 1u);
  ASSERT_DOUBLE_EQ(std::stod(systems.front().hardware_parameters.at("power_on_delay")), config.power_on_delay);
  robot_motion_hardware::MujocoHardware hardware;
  ASSERT_EQ(hardware.on_init(systems.front()), hw::CallbackReturn::SUCCESS);
  auto commands = hardware.export_command_interfaces();
  const auto states = hardware.export_state_interfaces();
  const rclcpp_lifecycle::State previous;
  ASSERT_EQ(hardware.on_configure(previous), hw::CallbackReturn::SUCCESS);
  for(auto& command : commands)
  {
    if(command.get_interface_name() == "effort")
    {
      command.set_value(1.0);
    }
  }
  ASSERT_EQ(hardware.write(start, period), hw::return_type::OK);
  std::this_thread::sleep_for(80ms);
  ASSERT_EQ(hardware.read(start, period), hw::return_type::OK);
  bool moving = false;
  for(const auto& state : states)
  {
    if(state.get_interface_name() == "effort")
    {
      EXPECT_DOUBLE_EQ(state.get_value(), 0.0);
    }
    if(state.get_interface_name() == "velocity" && std::abs(state.get_value()) > 0.1)
    {
      moving = true;
    }
  }
  EXPECT_TRUE(moving);
  ASSERT_EQ(hardware.on_activate(previous), hw::CallbackReturn::SUCCESS);
  for(const auto& command : commands)
  {
    EXPECT_DOUBLE_EQ(command.get_value(), 0.0);
  }
  std::this_thread::sleep_for(350ms);
  ASSERT_EQ(hardware.on_deactivate(previous), hw::CallbackReturn::SUCCESS);
  const auto* frame = hardware.try_acquire_mujoco_state();
  ASSERT_NE(frame, nullptr);
  ASSERT_GT(frame->time, config.power_on_delay);
  robot_mujoco_model::MujocoModel reference(robot->world_description());
  while(reference.data().time < config.power_on_delay)
  {
    reference.step();
  }
  const int elbow = mj_name2id(&reference.model(), mjOBJ_JOINT, "left_elbow_joint");
  ASSERT_GE(elbow, 0);
  const int index = reference.model().jnt_qposadr[elbow];
  ASSERT_GT(std::abs(reference.data().qpos[index]), 0.1);
  EXPECT_NEAR(frame->qpos[index], reference.data().qpos[index], 0.02);
  EXPECT_NEAR(frame->qvel[reference.model().jnt_dofadr[elbow]], 0.0, 0.05);
  ASSERT_EQ(hardware.on_configure(previous), hw::CallbackReturn::SUCCESS);
  EXPECT_EQ(hardware.on_cleanup(previous), hw::CallbackReturn::SUCCESS);
}

TEST_F(MujocoHardware, HoldsOnActivationAndRecapturesAfterImpedanceControl)
{
  const auto robot = RobotModelFactory::create({ "moveit", "unitree_g1", "none", BaseType::kFixed });
  hw::ResourceManager hardware(robot_motion_hardware::generate_hardware_description(*robot, mujoco_config), true, true);
  auto q = hardware.claim_state_interface("left_elbow_joint/position");
  auto dq = hardware.claim_state_interface("left_elbow_joint/velocity");
  auto other = hardware.claim_state_interface("right_elbow_joint/position");
  auto effort = hardware.claim_state_interface("left_elbow_joint/effort");
  auto target = hardware.claim_command_interface("left_elbow_joint/position");
  auto kp = hardware.claim_command_interface("left_elbow_joint/kp");
  auto kd = hardware.claim_command_interface("left_elbow_joint/kd");

  for(int i = 0; i < 100; ++i)
  {
    ASSERT_TRUE(hardware.write(start, period).ok);
    std::this_thread::sleep_for(2ms);
  }
  ASSERT_TRUE(hardware.read(start, period).ok);
  EXPECT_NEAR(q.get_value(), 0.0, 1e-3);
  EXPECT_NEAR(dq.get_value(), 0.0, 1e-3);
  EXPECT_GT(std::abs(effort.get_value()), 0.1);

  target.set_value(0.35);
  kp.set_value(60.0);
  kd.set_value(0.7);
  ASSERT_TRUE(hardware.write(start, period).ok);
  ASSERT_TRUE(wait_for_state(hardware, [&] {
    return hardware.write(start, period).ok && q.get_value() > 0.25 && std::abs(dq.get_value()) < 0.03;
  }));
  EXPECT_NEAR(other.get_value(), 0.0, 0.01);
  const double captured = q.get_value();
  target.set_value(0.0);
  kp.set_value(0.0);
  kd.set_value(0.0);
  ASSERT_TRUE(hardware.write(start, period).ok);
  std::this_thread::sleep_for(400ms);
  ASSERT_TRUE(hardware.read(start, period).ok);
  EXPECT_NEAR(q.get_value(), captured, 0.01);
  EXPECT_NEAR(dq.get_value(), 0.0, 0.01);

  // Repeated idle writes and lifecycle transitions must not reset the target to zero.
  ASSERT_TRUE(hardware.write(start, period).ok);
  rclcpp_lifecycle::State inactive(lifecycle_msgs::msg::State::PRIMARY_STATE_INACTIVE, "inactive");
  rclcpp_lifecycle::State active(lifecycle_msgs::msg::State::PRIMARY_STATE_ACTIVE, "active");
  ASSERT_EQ(hardware.set_component_state("MujocoHardware", inactive), hw::return_type::OK);
  ASSERT_EQ(hardware.set_component_state("MujocoHardware", active), hw::return_type::OK);
  std::this_thread::sleep_for(300ms);
  ASSERT_TRUE(hardware.read(start, period).ok);
  EXPECT_NEAR(q.get_value(), captured, 0.01);
  EXPECT_NEAR(dq.get_value(), 0.0, 0.01);
  target.set_value(-0.2);
  kp.set_value(60.0);
  kd.set_value(0.7);
  ASSERT_TRUE(hardware.write(start, period).ok);
  ASSERT_TRUE(wait_for_state(hardware, [&] { return q.get_value() < 0.0; }));
}

TEST_F(MujocoHardware, HoldsMeasuredPoseWhenWritesStopAndResumesOnFreshCommands)
{
  const auto robot = RobotModelFactory::create({ "moveit", "unitree_g1", "none", BaseType::kFixed });
  auto config = mujoco_config;
  config.write_timeout = 0.04;
  const auto xml = robot_motion_hardware::generate_hardware_description(*robot, config);
  auto systems = hw::parse_control_resources_from_urdf(xml);
  ASSERT_EQ(systems.size(), 1u);
  auto& info = systems.front();
  EXPECT_DOUBLE_EQ(std::stod(info.hardware_parameters.at("write_timeout")), 0.04);
  info.hardware_parameters["write_timeout"] = "0";
  robot_motion_hardware::MujocoHardware invalid;
  EXPECT_EQ(invalid.on_init(info), hw::CallbackReturn::ERROR);

  hw::ResourceManager hardware(xml, true, true);
  auto q = hardware.claim_state_interface("left_elbow_joint/position");
  auto dq = hardware.claim_state_interface("left_elbow_joint/velocity");
  auto effort = hardware.claim_state_interface("left_elbow_joint/effort");
  auto torque = hardware.claim_command_interface("left_elbow_joint/effort");
  torque.set_value(0.25);
  ASSERT_TRUE(hardware.write(start, period).ok);
  ASSERT_TRUE(wait_for_state(hardware, [&] { return effort.get_value() == 0.25; }));
  // No controller update, read or write is required for the bus thread to enter hold.
  std::this_thread::sleep_for(450ms);
  ASSERT_TRUE(hardware.read(start, period).ok);
  EXPECT_NE(effort.get_value(), 0.25);
  EXPECT_NEAR(dq.get_value(), 0.0, 0.01);
  const double held = q.get_value();
  EXPECT_GT(std::abs(held), 1e-4);
  std::this_thread::sleep_for(100ms);
  ASSERT_TRUE(hardware.read(start, period).ok);
  EXPECT_NEAR(q.get_value(), held, 1e-3);
  torque.set_value(-0.5);
  ASSERT_TRUE(hardware.write(start, period).ok);
  ASSERT_TRUE(wait_for_state(hardware, [&] { return effort.get_value() == -0.5; }));
}

TEST_F(MujocoHardware, PublishesWholeBatchesAndStopsOnlyTheRequestedJoint)
{
  const auto robot = RobotModelFactory::create({ "moveit", "unitree_g1" });
  hw::ResourceManager hardware(robot_motion_hardware::generate_hardware_description(*robot, mujoco_config), true, true);
  const std::string left_key = "left_elbow_joint/effort";
  const std::string right_key = "right_elbow_joint/effort";
  auto left = hardware.claim_command_interface(left_key);
  auto right = hardware.claim_command_interface(right_key);
  auto left_effort = hardware.claim_state_interface(left_key);
  auto right_effort = hardware.claim_state_interface(right_key);
  // Let both joints leave their activation hold before checking torque-only frames.
  left.set_value(0.01);
  right.set_value(-0.01);
  ASSERT_TRUE(hardware.write(start, period).ok);
  ASSERT_TRUE(wait_for_state(hardware, [&] { return left_effort.get_value() == 0.01; }));
  for(int i = 1; i <= 2000; ++i)
  {
    left.set_value(i * 0.001);
    right.set_value(-i * 0.001);
    ASSERT_TRUE(hardware.write(start, period).ok);
    ASSERT_TRUE(hardware.read(start, period).ok);
    ASSERT_EQ(left_effort.get_value(), -right_effort.get_value());
  }
  ASSERT_TRUE(wait_for_state(hardware, [&] { return left_effort.get_value() == 2.0; }));
  EXPECT_DOUBLE_EQ(right_effort.get_value(), -2.0);

  right.set_value(3.0);  // Not submitted until the next write().
  ASSERT_TRUE(hardware.perform_command_mode_switch({}, { left_key }));
  ASSERT_TRUE(wait_for_state(hardware, [&] { return left_effort.get_value() == 0.0; }));
  EXPECT_DOUBLE_EQ(right_effort.get_value(), -2.0);
  ASSERT_TRUE(hardware.write(start, period).ok);
  ASSERT_TRUE(wait_for_state(hardware, [&] { return right_effort.get_value() == 3.0; }));
  EXPECT_DOUBLE_EQ(left_effort.get_value(), 0.0);
}

TEST_F(MujocoHardware, LimitsTorqueAndStopsStaleCommands)
{
  const auto robot = RobotModelFactory::create({ "curobo", "unitree_g1" });
  hw::ResourceManager hardware(robot_motion_hardware::generate_hardware_description(*robot, mujoco_config), true, true);
  const std::string key = "left_elbow_joint/effort";
  auto command = hardware.claim_command_interface(key);
  auto effort = hardware.claim_state_interface(key);
  auto position = hardware.claim_state_interface("left_elbow_joint/position");
  const double limit = robot->urdf_model().getJoint("left_elbow_joint")->limits->effort;
  for(const double sign : { 1.0, -1.0 })
  {
    command.set_value(sign * 2 * limit);
    ASSERT_TRUE(hardware.write(start, period).ok);
    ASSERT_TRUE(wait_for_state(hardware, [&] { return effort.get_value() == sign * limit; }));
  }
  ASSERT_TRUE(hardware.perform_command_mode_switch({}, { key }));
  EXPECT_DOUBLE_EQ(command.get_value(), 0.0);
  ASSERT_TRUE(wait_for_state(hardware, [&] { return effort.get_value() == 0.0; }));

  using State = lifecycle_msgs::msg::State;
  rclcpp_lifecycle::State inactive(State::PRIMARY_STATE_INACTIVE, "inactive");
  rclcpp_lifecycle::State active(State::PRIMARY_STATE_ACTIVE, "active");
  command.set_value(1.0);
  ASSERT_TRUE(hardware.write(start, period).ok);
  ASSERT_TRUE(wait_for_state(hardware, [&] { return effort.get_value() == 1.0; }));
  ASSERT_EQ(hardware.set_component_state("MujocoHardware", inactive), hw::return_type::OK);
  EXPECT_DOUBLE_EQ(command.get_value(), 0.0);
  const double frozen = position.get_value();
  command.set_value(2.0);
  ASSERT_TRUE(hardware.write(start, period).ok);
  ASSERT_TRUE(hardware.read(start, period).ok);
  EXPECT_DOUBLE_EQ(position.get_value(), frozen);
  ASSERT_EQ(hardware.set_component_state("MujocoHardware", active), hw::return_type::OK);
  EXPECT_DOUBLE_EQ(command.get_value(), 0.0);
  EXPECT_DOUBLE_EQ(effort.get_value(), 0.0);
  EXPECT_DOUBLE_EQ(position.get_value(), frozen);
  // Re-activation captures the stopped position, not the stale command or reset pose.
  ASSERT_TRUE(wait_for_state(hardware, [&] { return effort.get_value() != 0.0; }));
  EXPECT_NE(effort.get_value(), 2.0);
  EXPECT_LE(std::abs(effort.get_value()), limit);
  rclcpp_lifecycle::State unconfigured(State::PRIMARY_STATE_UNCONFIGURED, "unconfigured");
  ASSERT_EQ(hardware.set_component_state("MujocoHardware", unconfigured), hw::return_type::OK);
  ASSERT_EQ(hardware.set_component_state("MujocoHardware", inactive), hw::return_type::OK);
  ASSERT_TRUE(hardware.read(start, period).ok);
  EXPECT_DOUBLE_EQ(position.get_value(), 0.0);
  EXPECT_DOUBLE_EQ(command.get_value(), 0.0);
}

TEST_F(MujocoHardware, RecomputesImpedanceEveryStepAndClampsCombinedTorque)
{
  // A horizontal unit mass stays at rest until the first command, regardless of thread timing.
  const std::string xml = R"(<robot name="slider">
    <link name="world"/>
    <link name="mass"><inertial><mass value="1"/>
      <inertia ixx="1" iyy="1" izz="1" ixy="0" ixz="0" iyz="0"/></inertial></link>
    <joint name="slide" type="prismatic"><parent link="world"/><child link="mass"/>
      <axis xyz="1 0 0"/><limit lower="-10" upper="10" velocity="100" effort="20"/></joint>
    <ros2_control name="MujocoHardware" type="system">
      <hardware><plugin>robot_motion_hardware/MujocoHardware</plugin></hardware>
      <joint name="slide">
        <command_interface name="position"/><command_interface name="velocity"/>
        <command_interface name="effort"><param name="max">4</param></command_interface>
        <command_interface name="kp"/><command_interface name="kd"/>
        <state_interface name="position"/><state_interface name="velocity"/><state_interface name="effort"/>
      </joint>
    </ros2_control></robot>)";
  hw::ResourceManager hardware(xml, true, true);
  auto q = hardware.claim_state_interface("slide/position");
  auto dq = hardware.claim_state_interface("slide/velocity");
  auto effort = hardware.claim_state_interface("slide/effort");
  auto target = hardware.claim_command_interface("slide/position");
  auto velocity = hardware.claim_command_interface("slide/velocity");
  auto ff = hardware.claim_command_interface("slide/effort");
  auto kp = hardware.claim_command_interface("slide/kp");
  auto kd = hardware.claim_command_interface("slide/kd");
  target.set_value(0.2);
  velocity.set_value(-0.5);
  ff.set_value(1.0);
  kp.set_value(50.0);
  kd.set_value(0.1);
  ASSERT_TRUE(hardware.write(start, period).ok);
  ASSERT_TRUE(wait_for_state(hardware, [&] { return effort.get_value() == 4.0; }));
  kp.set_value(2.0);
  ASSERT_TRUE(hardware.write(start, period).ok);
  ASSERT_TRUE(wait_for_state(hardware, [&] { return effort.get_value() < 4.0; }));
  const double first = effort.get_value();
  ASSERT_TRUE(wait_for_state(hardware, [&] { return effort.get_value() != first; }));
  // Recover the pre-step state from MuJoCo's semi-implicit Euler update.
  const double previous_q = q.get_value() - period.seconds() * dq.get_value();
  const double previous_dq = dq.get_value() - period.seconds() * effort.get_value();
  EXPECT_NEAR(effort.get_value(), 1.0 + 2.0 * (0.2 - previous_q) + 0.1 * (-0.5 - previous_dq), 1e-11);
  ASSERT_TRUE(hardware.perform_command_mode_switch({}, { "slide/kd" }));
  for(auto* command : { &target, &velocity, &ff, &kp, &kd })
  {
    EXPECT_DOUBLE_EQ(command->get_value(), 0.0);
  }
  // Clearing impedance brakes the slider and holds the release point.
  ASSERT_TRUE(wait_for_state(hardware, [&] { return std::abs(dq.get_value()) < 1e-5; }));
  EXPECT_LT(std::abs(effort.get_value()), 0.01);
  EXPECT_GT(q.get_value(), 0.0);
}

TEST_F(MujocoHardware, RejectsNegativeGainsAndOverflow)
{
  const auto robot = RobotModelFactory::create({ "curobo", "unitree_g1" });
  for(const std::string field : { "kp", "kd", "position" })
  {
    hw::ResourceManager hardware(robot_motion_hardware::generate_hardware_description(*robot, mujoco_config), true,
                                 true);
    auto gain = hardware.claim_command_interface("left_knee_joint/kp");
    gain.set_value(2.0);
    if(field == "kp")
    {
      gain.set_value(-1.0);
    }
    else
    {
      hardware.claim_command_interface("left_knee_joint/" + field)
          .set_value(field == "kd" ? -1.0 : std::numeric_limits<double>::max());
    }
    if(field == "position")
    {
      // A finite command can overflow only when the simulation thread computes torque.
      ASSERT_TRUE(hardware.write(start, period).ok);
      const auto deadline = std::chrono::steady_clock::now() + 1s;
      while(hardware.read(start, period).ok)
      {
        ASSERT_LT(std::chrono::steady_clock::now(), deadline);
        std::this_thread::sleep_for(500us);
      }
    }
    else
    {
      EXPECT_FALSE(hardware.write(start, period).ok);
    }
    EXPECT_DOUBLE_EQ(gain.get_value(), 0.0);
  }
}

TEST_F(MujocoHardware, RejectsNonFiniteCommandBeforeAdvancing)
{
  const auto robot = RobotModelFactory::create({ "curobo", "unitree_g1" });
  hw::ResourceManager hardware(robot_motion_hardware::generate_hardware_description(*robot, mujoco_config), true, true);
  auto left = hardware.claim_command_interface("left_knee_joint/effort");
  auto right = hardware.claim_command_interface("right_knee_joint/effort");
  left.set_value(3.0);
  right.set_value(std::numeric_limits<double>::quiet_NaN());
  EXPECT_FALSE(hardware.write(start, period).ok);
  EXPECT_DOUBLE_EQ(left.get_value(), 0.0);
  EXPECT_DOUBLE_EQ(right.get_value(), 0.0);
  EXPECT_FALSE(hardware.command_interface_is_available("left_knee_joint/effort"));
}

TEST_F(MujocoHardware, RejectsInvalidInterfaces)
{
  const auto robot = RobotModelFactory::create({ "curobo", "unitree_g1" });
  const auto xml = robot_motion_hardware::generate_hardware_description(*robot, mujoco_config);
  for(const auto& [before, after] : std::vector<std::pair<std::string, std::string>>{
          { "command_interface name=\"effort\"", "command_interface name=\"position\"" },
          { "name=\"left_knee_joint\"", "name=\"world_joint\"" } })
  {
    auto invalid = xml;
    const auto pos = invalid.find(before, invalid.find("<ros2_control"));
    ASSERT_NE(pos, std::string::npos);
    invalid.replace(pos, before.size(), after);
    EXPECT_THROW(hw::ResourceManager(invalid, true, true), std::runtime_error);
  }
}
}  // namespace
