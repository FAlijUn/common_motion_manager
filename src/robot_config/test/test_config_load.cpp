#include <robot_config/config_load.hpp>

#include <gtest/gtest.h>

#include <fstream>
#include <limits>
#include <stdexcept>

namespace
{
TEST(ConfigLoad, ReadsInstalledConfig)
{
  const auto config = robot_config::ConfigLoad::load_robot_config();
  EXPECT_FALSE(config.motion_backend.empty());
  EXPECT_FALSE(config.robot_body.empty());
  EXPECT_FALSE(config.end_effector.empty());
}

class ConfigFile : public testing::Test
{
protected:
  const std::filesystem::path path = std::filesystem::path(testing::TempDir()) / "robot_config_test.yaml";

  void write(const std::string& yaml)
  {
    std::ofstream file(path);
    ASSERT_TRUE(file << yaml);
  }

  void TearDown() override
  {
    std::filesystem::remove(path);
  }
};

TEST_F(ConfigFile, ReadsExplicitSelection)
{
  write("robot: {motion_backend: curobo, robot_body: unitree_g1, end_effector: unitree_g1}");
  const auto config = robot_config::ConfigLoad::load_robot_config(path);
  EXPECT_EQ(config.motion_backend, "curobo");
  EXPECT_EQ(config.robot_body, "unitree_g1");
  EXPECT_EQ(config.end_effector, "unitree_g1");
  EXPECT_EQ(config.base_type, robot_config::BaseType::kFloating);
  EXPECT_TRUE(config.hardware.plugin.empty());
}

TEST_F(ConfigFile, ReadsOrderedImuFramesAndRejectsInvalidNames)
{
  const std::string robot = "robot:\n  motion_backend: moveit\n  robot_body: unitree_g1\n";
  const auto hardware = robot + "hardware:\n  plugin: robot_motion_hardware/MujocoHardware\n";
  write(hardware);
  EXPECT_TRUE(robot_config::ConfigLoad::load_robot_config(path).hardware.imu_frames.empty());
  EXPECT_DOUBLE_EQ(robot_config::ConfigLoad::load_robot_config(path).hardware.imu_rate, 200.0);
  write(hardware + "  imu_rate: 100");
  EXPECT_DOUBLE_EQ(robot_config::ConfigLoad::load_robot_config(path).hardware.imu_rate, 100.0);
  for(const auto* value : {"0", "-1", ".nan", ".inf", "bad"})
  {
    write(hardware + "  imu_rate: " + value);
    EXPECT_THROW(robot_config::ConfigLoad::load_robot_config(path), std::invalid_argument) << value;
  }
  const auto prefix = hardware + "  imu_frames: ";
  write(prefix + "[]");
  EXPECT_TRUE(robot_config::ConfigLoad::load_robot_config(path).hardware.imu_frames.empty());
  write(prefix + "[imu_in_torso, imu_in_pelvis]");
  EXPECT_EQ(robot_config::ConfigLoad::load_robot_config(path).hardware.imu_frames,
            (std::vector<std::string>{ "imu_in_torso", "imu_in_pelvis" }));
  for(const auto* value : {"null", "imu", "{}", "['']", "['two names']", "[imu, imu]", "[null]"})
  {
    write(prefix + value);
    EXPECT_THROW(robot_config::ConfigLoad::load_robot_config(path), std::invalid_argument) << value;
  }
}

TEST_F(ConfigFile, ReadsHardwarePlugin)
{
  const std::string robot = "robot: {motion_backend: moveit, robot_body: unitree_g1}\n";
  write(robot + "hardware: {plugin: robot_motion_hardware/MujocoHardware}");
  const auto mujoco = robot_config::ConfigLoad::load_robot_config(path).hardware;
  EXPECT_EQ(mujoco.plugin, "robot_motion_hardware/MujocoHardware");
  EXPECT_DOUBLE_EQ(mujoco.power_on_delay, 0.0);
  EXPECT_FALSE(mujoco.write_timeout);
  write(robot + "hardware: {plugin: robot_motion_hardware/MujocoHardware, write_timeout: 0.25}");
  EXPECT_EQ(robot_config::ConfigLoad::load_robot_config(path).hardware.write_timeout, 0.25);
  for(const std::string value : {"0", "-1", ".nan", ".inf", "bad", "null"})
  {
    write(robot + "hardware: {plugin: robot_motion_hardware/MujocoHardware, write_timeout: " + value + "}");
    EXPECT_THROW(robot_config::ConfigLoad::load_robot_config(path), std::invalid_argument) << value;
  }
  write(robot + "hardware: {plugin: robot_motion_hardware/MujocoHardware, power_on_delay: 2.5}");
  EXPECT_DOUBLE_EQ(robot_config::ConfigLoad::load_robot_config(path).hardware.power_on_delay, 2.5);
  for(const std::string value : {"-1", ".nan", ".inf", "bad", "null"})
  {
    write(robot + "hardware: {plugin: robot_motion_hardware/MujocoHardware, power_on_delay: " + value + "}");
    EXPECT_THROW(robot_config::ConfigLoad::load_robot_config(path), std::invalid_argument) << value;
  }
}

TEST_F(ConfigFile, ReadsVirtualSupportAndValidatesFloatingBase)
{
  const std::string robot = "robot: {motion_backend: moveit, robot_body: unitree_g1, base_type: floating}\n";
  const std::string hardware = "hardware:\n  plugin: robot_motion_hardware/MujocoHardware\n";
  write(robot + hardware);
  EXPECT_FALSE(robot_config::ConfigLoad::load_robot_config(path).hardware.virtual_support.enabled);
  const auto section = hardware + "  virtual_support: ";
  write(robot + section + "{enabled: true, body: base_link, initial_lift_height: 0.12, max_lift_speed: 0.08, "
                          "max_force: 700, max_torque: 90}");
  const auto settings = robot_config::ConfigLoad::load_robot_config(path).hardware.virtual_support;
  EXPECT_TRUE(settings.enabled);
  EXPECT_EQ(settings.body, "base_link");
  EXPECT_DOUBLE_EQ(settings.initial_lift_height, 0.12);
  EXPECT_EQ(settings.max_lift_speed, 0.08);
  EXPECT_EQ(settings.max_force, 700.0);
  EXPECT_EQ(settings.max_torque, 90.0);
  for(const auto* value : {"[]", "{enabled: bad}", "{body: ' '}", "{initial_lift_height: -1}",
                           "{max_force: .nan}", "{max_torque: 0}", "{max_lift_speed: -1}"})
  {
    write(robot + section + value);
    EXPECT_THROW(robot_config::ConfigLoad::load_robot_config(path), std::invalid_argument) << value;
  }
  const std::string fixed = "robot: {motion_backend: moveit, robot_body: unitree_g1, base_type: fixed}\n";
  write(fixed + section + "{enabled: true}");
  EXPECT_THROW(robot_config::ConfigLoad::load_robot_config(path), std::invalid_argument);
  write(fixed + section + "{enabled: false}");
  EXPECT_FALSE(robot_config::ConfigLoad::load_robot_config(path).hardware.virtual_support.enabled);
}

TEST_F(ConfigFile, RejectsMalformedHardwareYaml)
{
  for(const std::string entry : {"null", "[]", "{}", "{plugin: ' '}", "{plugin: [test]}"})
  {
    write("robot: {motion_backend: moveit, robot_body: unitree_g1}\nhardware: " + entry);
    EXPECT_THROW(robot_config::ConfigLoad::load_robot_config(path), std::invalid_argument) << entry;
  }
}

TEST_F(ConfigFile, ReadsControllerManagerSettingsAndDefaults)
{
  const std::string robot = "robot: {motion_backend: moveit, robot_body: unitree_g1}\n";
  write(robot);
  auto settings = robot_config::ConfigLoad::load_robot_config(path).controller_manager;
  EXPECT_DOUBLE_EQ(settings.update_rate, 500.0);
  EXPECT_EQ(settings.thread_priority, 0);

  write(robot + "controller_manager: {update_rate: 250.5, thread_priority: 50}");
  settings = robot_config::ConfigLoad::load_robot_config(path).controller_manager;
  EXPECT_DOUBLE_EQ(settings.update_rate, 250.5);
  EXPECT_EQ(settings.thread_priority, 50);

  write(robot + "controller_manager: {thread_priority: 99}");
  settings = robot_config::ConfigLoad::load_robot_config(path).controller_manager;
  EXPECT_DOUBLE_EQ(settings.update_rate, 500.0);
  EXPECT_EQ(settings.thread_priority, 99);
}

TEST_F(ConfigFile, RejectsMalformedControllerManagerYaml)
{
  for(const std::string entry : {"[]", "null", "{update_rate: abc}", "{thread_priority: 1.5}", "{thread_priority: null}"})
  {
    write("robot: {motion_backend: moveit, robot_body: unitree_g1}\ncontroller_manager: " + entry);
    EXPECT_THROW(robot_config::ConfigLoad::load_robot_config(path), std::invalid_argument) << entry;
  }
}

TEST_F(ConfigFile, ReadsTaskManagerSettingsAndDefaults)
{
  const std::string robot = "robot: {motion_backend: moveit, robot_body: unitree_g1}\n";
  write(robot);
  EXPECT_DOUBLE_EQ(robot_config::ConfigLoad::load_robot_config(path).task_manager.update_rate, 100.0);

  write(robot + "task_manager: {}");
  EXPECT_DOUBLE_EQ(robot_config::ConfigLoad::load_robot_config(path).task_manager.update_rate, 100.0);

  write(robot + "controller_manager: {update_rate: 250.5, thread_priority: 50}\ntask_manager: {update_rate: 80.5}");
  const auto config = robot_config::ConfigLoad::load_robot_config(path);
  EXPECT_DOUBLE_EQ(config.task_manager.update_rate, 80.5);
  EXPECT_DOUBLE_EQ(config.controller_manager.update_rate, 250.5);
  EXPECT_EQ(config.controller_manager.thread_priority, 50);
}

TEST_F(ConfigFile, RejectsMalformedTaskManagerYaml)
{
  for(const std::string entry : {"[]", "null", "{update_rate: abc}", "{update_rate: null}", "{update_rate: 0}",
                                 "{update_rate: -1}", "{update_rate: .nan}", "{update_rate: .inf}"})
  {
    write("robot: {motion_backend: moveit, robot_body: unitree_g1}\ntask_manager: " + entry);
    EXPECT_THROW(robot_config::ConfigLoad::load_robot_config(path), std::invalid_argument) << entry;
  }
}

TEST_F(ConfigFile, ReadsBaseType)
{
  for(const auto type : {robot_config::BaseType::kFixed, robot_config::BaseType::kFloating})
  {
    write(std::string("robot: {motion_backend: moveit, robot_body: unitree_g1, base_type: ") +
          robot_config::to_string(type) + "}");
    EXPECT_EQ(robot_config::ConfigLoad::load_robot_config(path).base_type, type);
  }
}

TEST_F(ConfigFile, DefaultsToNoTool)
{
  for(const std::string entry : {"", "end_effector:", "end_effector: ''", "end_effector: none"})
  {
    write("robot:\n  motion_backend: moveit\n  robot_body: unitree_g1\n  " + entry);
    EXPECT_EQ(robot_config::ConfigLoad::load_robot_config(path).end_effector, "none") << entry;
  }
}

TEST_F(ConfigFile, RejectsInvalidFields)
{
  for(const std::string yaml : {"robot: []", "robot: {robot_body: unitree_g1}",
                                "robot: {motion_backend: moveit}", "robot: {motion_backend: other, robot_body: g1}",
                                "robot: {motion_backend: moveit, robot_body: '', end_effector: none}",
                                "robot: {motion_backend: moveit, robot_body: g1, base_type: planar}",
                                "robot: {motion_backend: moveit, robot_body: g1, base_type: [floating]}",
                                "robot: {motion_backend: moveit, robot_body: g1, base_type: null}",
                                "robot: {motion_backend: moveit, robot_body: g1, end_effector: [left, right]}"})
  {
    write(yaml);
    EXPECT_THROW(robot_config::ConfigLoad::load_robot_config(path), std::invalid_argument) << yaml;
  }
}

TEST_F(ConfigFile, ReportsMalformedYaml)
{
  write("robot: [");
  EXPECT_THROW(robot_config::ConfigLoad::load_robot_config(path), std::runtime_error);
}

TEST(ConfigLoad, LoadsG1GroupMappings)
{
  const auto config = robot_config::ConfigLoad::load_robot_groups();
  EXPECT_EQ(config.groups.size(), 7u);
  ASSERT_EQ(config.passthrough_controllers.size(), 3u);
  const auto& lower = config.passthrough_controllers.at("lower_body_passthrough_controller");
  EXPECT_EQ(lower.plugin, "robot_controllers/PassThroughCommandController");
  EXPECT_EQ(lower.controllers,
            (std::vector<std::string>{"left_leg_controller", "right_leg_controller", "waist_controller"}));
  EXPECT_EQ(config.groups.at("left_arm").controller, "left_arm_controller");
  EXPECT_EQ(config.groups.at("left_arm").plugin, "robot_controllers/JointCommandController");
  EXPECT_FALSE(config.groups.at("waist").optional);
  EXPECT_TRUE(config.groups.at("right_hand").optional);
  for(const auto& [name, group] : config.groups)
  {
    EXPECT_TRUE(group.activate_on_start) << name;
  }
  EXPECT_THROW(robot_config::ConfigLoad::body_config_directory("../unitree_g1"), std::invalid_argument);
}

TEST_F(ConfigFile, RejectsInvalidPassThroughRoutes)
{
  for(const std::string routes : {
          "[]", "{c: {plugin: test/P, controllers: [c]}}", "{p: {controllers: [c]}}",
          "{p: {plugin: test/P}}", "{p: {plugin: ' ', controllers: [c]}}",
          "{p: {plugin: test/P, controllers: []}}", "{p: {plugin: test/P, controllers: [missing]}}",
          "{p: {plugin: test/P, controllers: [c, c]}}",
          "{p: {plugin: test/P, controllers: [c]}, q: {plugin: test/P, controllers: [c]}}"})
  {
    write("groups: {arm: {controller: c, plugin: example/Arm}}\npassthrough_controllers: " + routes);
    EXPECT_THROW(robot_config::ConfigLoad::load_robot_groups(path), std::invalid_argument) << routes;
  }
}

TEST_F(ConfigFile, SelectsStartupIndependentlyOfOptionalAssembly)
{
  write(R"(groups:
  arm: {controller: arm_controller, plugin: example/Arm, activate_on_start: false}
  hand: {controller: hand_controller, plugin: example/Hand, optional: true}
  leg: {controller: leg_controller, plugin: example/Leg, activate_on_start: true}
)");
  const auto config = robot_config::ConfigLoad::load_robot_groups(path);
  EXPECT_FALSE(config.groups.at("arm").activate_on_start);
  EXPECT_TRUE(config.groups.at("hand").optional);
  EXPECT_FALSE(config.groups.at("hand").activate_on_start);
  EXPECT_FALSE(config.groups.at("leg").optional);
  EXPECT_TRUE(config.groups.at("leg").activate_on_start);
}

TEST_F(ConfigFile, ReadsPluginAndInstanceNameIndependently)
{
  write(R"(groups:
  left: {controller: left_controller, plugin: example/Arm}
  right: {controller: right_controller, plugin: example/Arm}
  waist: {controller: waist_controller, plugin: example/Waist}
)");
  const auto config = robot_config::ConfigLoad::load_robot_groups(path);
  EXPECT_EQ(config.groups.at("left").controller, "left_controller");
  EXPECT_EQ(config.groups.at("right").controller, "right_controller");
  EXPECT_EQ(config.groups.at("left").plugin, "example/Arm");
  EXPECT_EQ(config.groups.at("right").plugin, "example/Arm");
  EXPECT_EQ(config.groups.at("waist").plugin, "example/Waist");
}

TEST_F(ConfigFile, RejectsInvalidGroupMappings)
{
  for(const std::string yaml : {
          "groups: {}", "groups: {arm: {plugin: example/Arm}}", "groups: {arm: {controller: c}}",
          "groups: {arm: {controller: c, plugin: null}}", "groups: {arm: {controller: c, plugin: ''}}",
          "groups: {arm: {controller: c, plugin: ' '}}", "groups: {arm: {controller: c, plugin: [example/Arm]}}",
          "groups: {arm: {controller: c, plugin: example/Arm, optional: bad}}",
          "groups: {arm: {controller: c, plugin: example/Arm, activate_on_start: bad}}",
          "groups: {arm: {controller: c, plugin: example/Arm, activate_on_start: null}}",
          "groups: {arm: {controller: c, plugin: example/Arm, activate_on_start: [true]}}",
          "groups: {left: {controller: c, plugin: example/Arm}, right: {controller: c, plugin: example/Arm}}",
          "groups: {arm: {controller: a, plugin: example/Arm}, arm: {controller: b, plugin: example/Arm}}"})
  {
    write(yaml);
    EXPECT_THROW(robot_config::ConfigLoad::load_robot_groups(path), std::invalid_argument) << yaml;
  }
}

TEST(ConfigLoad, ReadsInstalledController)
{
  const auto config = robot_config::ConfigLoad::load_controller_config("waist_controller");
  EXPECT_EQ(config.joints, (std::vector<std::string>{"waist_yaw_joint", "waist_roll_joint", "waist_pitch_joint"}));
}

TEST_F(ConfigFile, LoadsControllerDefaultsAndOverrides)
{
  write(R"(defaults: {command_timeout: 0.3, ramp_duration: 0.2, max_kp: 100, max_kd: 2}
left: {joints: [j2, j1], ramp_duration: 0, max_position: 1.5, max_velocity: 2.5, max_effort: 3, max_kp: 20}
right: {joints: [j3]}
)");
  const auto left = robot_config::ConfigLoad::load_controller_config("left", path);
  EXPECT_EQ(left.joints, (std::vector<std::string>{"j2", "j1"}));
  EXPECT_DOUBLE_EQ(left.command_timeout, 0.3);
  EXPECT_DOUBLE_EQ(left.ramp_duration, 0.0);
  EXPECT_DOUBLE_EQ(left.max_position, 1.5);
  EXPECT_DOUBLE_EQ(left.max_velocity, 2.5);
  EXPECT_DOUBLE_EQ(left.max_effort, 3.0);
  EXPECT_DOUBLE_EQ(left.max_kp, 20.0);
  EXPECT_DOUBLE_EQ(left.max_kd, 2.0);
  const auto right = robot_config::ConfigLoad::load_controller_config("right", path);
  EXPECT_DOUBLE_EQ(right.max_kp, 100.0);
  EXPECT_DOUBLE_EQ(right.max_effort, std::numeric_limits<double>::max());
  EXPECT_DOUBLE_EQ(right.ramp_duration, 0.2);
  write("left: {joints: [j1]}");
  const auto minimal = robot_config::ConfigLoad::load_controller_config("left", path);
  EXPECT_DOUBLE_EQ(minimal.command_timeout, 0.1);
  EXPECT_DOUBLE_EQ(minimal.ramp_duration, 0.1);
}

TEST_F(ConfigFile, RejectsInvalidControllerConfig)
{
  for(const std::string yaml : {"other: {joints: [a]}", "arm: {}", "arm: {joints: []}", "arm: {joints: a}",
      "arm: {joints: [a, a]}", "arm: {joints: [a/b]}", "arm: {joints: [null]}", "arm: {joints: ['']}",
      "arm: {joints: [a], command_timeout: 0}", "arm: {joints: [a], ramp_duration: -1}",
      "arm: {joints: [a], max_effort: .inf}", "arm: {joints: [a], max_kp: bad}",
      "arm: {joints: [a], max_kd: -1}", "defaults: []\narm: {joints: [a]}"})
  {
    write(yaml);
    EXPECT_THROW(robot_config::ConfigLoad::load_controller_config("arm", path), std::invalid_argument) << yaml;
  }
}

TEST_F(ConfigFile, ReadsTrajectoryModesAndPerJointLimits)
{
  write(R"(defaults:
  control_mode: ruckig
  trajectory: {max_velocity: 2, max_acceleration: 4, max_jerk: 10}
arm: {joints: [j2, j1], trajectory: {max_velocity: [1.5, 1]}}
leg: {joints: [k], control_mode: direct}
waist: {joints: [w], control_mode: jtc, trajectory: {duration: 0.5}}
)");
  const auto arm = robot_config::ConfigLoad::load_controller_config("arm", path);
  EXPECT_EQ(arm.control_mode, robot_common::ControlMode::kRuckig);
  EXPECT_EQ(arm.trajectory.max_velocity, (std::vector<double>{1.5, 1.0}));
  EXPECT_EQ(arm.trajectory.max_acceleration, (std::vector<double>{4.0, 4.0}));
  EXPECT_EQ(arm.trajectory.max_jerk, (std::vector<double>{10.0, 10.0}));
  const auto waist = robot_config::ConfigLoad::load_controller_config("waist", path);
  EXPECT_EQ(waist.control_mode, robot_common::ControlMode::kJtc);
  EXPECT_DOUBLE_EQ(waist.trajectory.duration, 0.5);
  EXPECT_TRUE(robot_config::ConfigLoad::load_controller_config("leg", path).trajectory.has_ruckig_limits());
  EXPECT_EQ(robot_config::ConfigLoad::load_controller_config("leg", path).control_mode, robot_common::ControlMode::kDirect);
}

TEST_F(ConfigFile, RejectsInvalidTrajectorySettings)
{
  for(const std::string entry : {"unknown", "jtc", "direct, trajectory: {max_velocity: 1}",
                                 "ruckig, trajectory: {max_velocity: 1, max_acceleration: 2}",
                                 "ruckig, trajectory: {max_velocity: 1, max_acceleration: -2, max_jerk: 5}",
                                 "ruckig, trajectory: {max_velocity: [1], max_acceleration: 2, max_jerk: 5}",
                                 "ruckig, trajectory: {max_velocity: 1, max_acceleration: 2, max_jerk: .inf}"})
  {
    write("arm: {joints: [a, b], control_mode: " + entry + "}");
    EXPECT_THROW(robot_config::ConfigLoad::load_controller_config("arm", path), std::invalid_argument) << entry;
  }
}
}  // namespace
