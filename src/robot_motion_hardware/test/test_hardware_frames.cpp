#include <robot_common/triple_buffer.hpp>
#include <robot_motion_hardware/hardware_command.hpp>
#include <robot_motion_hardware/hardware_state.hpp>
#include <robot_motion_hardware/joint_hold.hpp>

#include <gtest/gtest.h>

#include <array>
#include <limits>

namespace
{
TEST(HardwareFrames, OnlyPublishedCommandsBeforeTheWriteDeadlineAreFresh)
{
  robot_motion_hardware::HardwareCommand frame(1);
  const auto now = std::chrono::steady_clock::now();
  const auto timeout = std::chrono::milliseconds(100);
  frame.stamp = now;
  EXPECT_FALSE(frame.fresh(now, timeout));
  frame.sequence = 1;
  EXPECT_FALSE(frame.fresh(now - timeout, timeout));
  EXPECT_TRUE(frame.fresh(now, timeout));
  EXPECT_TRUE(frame.fresh(now + std::chrono::milliseconds(99), timeout));
  EXPECT_FALSE(frame.fresh(now + timeout, timeout));
}

TEST(JointHold, CapturesMeasuredPositionOnceAndBuildsMotorCommandsWithDriverGains)
{
  robot_motion_hardware::JointHold hold;
  const robot_motion_hardware::JointCommand motion{ 1.0, 0.5, 2.0, 10.0, 0.4 };
  const robot_motion_hardware::JointCommand idle{};
  hold.update(0.1, &motion);
  EXPECT_EQ(hold.mode(), robot_motion_hardware::HardwareMode::kPassive);
  EXPECT_FALSE(hold.hold_command(10.0, 0.4));
  hold.activate(0.2);
  hold.update(0.25, &idle);
  EXPECT_DOUBLE_EQ(hold.position(), 0.2);
  hold.update(0.3, &motion);
  EXPECT_EQ(hold.mode(), robot_motion_hardware::HardwareMode::kControl);
  EXPECT_FALSE(hold.hold_command(10.0, 0.4));
  hold.update(0.7, &idle);
  hold.update(0.8, &idle);
  hold.update(0.9, nullptr);
  const auto command = hold.hold_command(8.0, 0.3);
  ASSERT_TRUE(command);
  EXPECT_DOUBLE_EQ(command->position, 0.7);
  EXPECT_DOUBLE_EQ(command->velocity, 0.0);
  EXPECT_DOUBLE_EQ(command->effort, 0.0);
  EXPECT_DOUBLE_EQ(command->kp, 8.0);
  EXPECT_DOUBLE_EQ(command->kd, 0.3);
  EXPECT_FALSE(hold.hold_command(0.0, 0.3));
  EXPECT_FALSE(hold.hold_command(8.0, -0.1));
  EXPECT_FALSE(hold.hold_command(std::numeric_limits<double>::infinity(), 0.3));
  hold.deactivate();
  hold.update(0.0, nullptr);
  EXPECT_EQ(hold.mode(), robot_motion_hardware::HardwareMode::kPassive);
}

TEST(JointHold, DistinguishesZeroTorqueFromLostWritesAndAcceptsNewControl)
{
  robot_motion_hardware::JointHold hold;
  hold.activate(0.0);
  const robot_motion_hardware::JointCommand torque{ 0.0, 0.0, 1.0, 0.0, 0.0 };
  const robot_motion_hardware::JointCommand zero{};
  hold.update(0.1, &torque);
  hold.update(0.2, &zero);
  EXPECT_EQ(hold.mode(), robot_motion_hardware::HardwareMode::kControl);
  hold.update(0.3, nullptr);
  hold.update(0.4, nullptr);
  EXPECT_EQ(hold.mode(), robot_motion_hardware::HardwareMode::kHold);
  EXPECT_DOUBLE_EQ(hold.position(), 0.3);
  hold.update(0.4, &torque);
  EXPECT_EQ(hold.mode(), robot_motion_hardware::HardwareMode::kControl);
}

TEST(HardwareFrames, InitializesEachJointAndBothFrameHeaders)
{
  for(const std::size_t count : { 1u, 29u, 43u })
  {
    const robot_motion_hardware::HardwareState state(count);
    const robot_motion_hardware::HardwareCommand command(count);
    EXPECT_EQ(state.sequence, 0u);
    EXPECT_EQ(command.sequence, 0u);
    EXPECT_EQ(state.stamp, std::chrono::steady_clock::time_point{});
    EXPECT_EQ(command.stamp, std::chrono::steady_clock::time_point{});
    ASSERT_TRUE(state.has_joint_count(count));
    ASSERT_EQ(command.joints.size(), count);
    for(std::size_t i = 0; i < count; ++i)
    {
      EXPECT_DOUBLE_EQ(state.joints.position[i], 0.0);
      EXPECT_DOUBLE_EQ(state.joints.velocity[i], 0.0);
      EXPECT_DOUBLE_EQ(state.joints.effort[i], 0.0);
      for(const auto& field : robot_motion_hardware::kCommandFields)
      {
        EXPECT_DOUBLE_EQ(command.joints[i].*field.value, 0.0);
      }
    }
  }
}

TEST(HardwareFrames, ChecksFeedbackAndReusesJointCommandValidation)
{
  robot_motion_hardware::HardwareState state(1);
  robot_motion_hardware::HardwareCommand command(1);
  EXPECT_TRUE(state.valid_joint(0));
  EXPECT_TRUE(command.joints[0].valid());
  const double invalid = std::numeric_limits<double>::quiet_NaN();
  state.joints.position[0] = invalid;
  EXPECT_FALSE(state.valid_joint(0));
  state.joints.position[0] = 0.0;
  state.joints.velocity[0] = invalid;
  EXPECT_FALSE(state.valid_joint(0));
  state.joints.velocity[0] = 0.0;
  state.joints.effort[0] = std::numeric_limits<double>::infinity();
  EXPECT_FALSE(state.valid_joint(0));
  command.joints[0].kd = -1.0;
  EXPECT_FALSE(command.joints[0].valid());
}

TEST(HardwareFrames, PreservesExportedAddressesWhenCopyingJointFeedback)
{
  robot_motion_hardware::HardwareState state({ "hip", "knee" });
  robot_common::TripleBuffer feedback(state);
  const auto* position = state.joints.position.data();
  const auto* velocity = state.joints.velocity.data();
  const auto* effort = state.joints.effort.data();
  for(int i = 1; i <= 10; ++i)
  {
    auto& frame = feedback.write_buffer();
    frame.joints.position[1] = i;
    frame.joints.velocity[1] = -i;
    frame.joints.header.stamp.sec = i;
    feedback.publish();
    ASSERT_TRUE(feedback.try_acquire());
    ASSERT_TRUE(state.copy_values_from(feedback.read_buffer()));
    ASSERT_EQ(state.joints.position.data(), position);
    ASSERT_EQ(state.joints.velocity.data(), velocity);
    ASSERT_EQ(state.joints.effort.data(), effort);
    EXPECT_DOUBLE_EQ(position[1], i);
    EXPECT_DOUBLE_EQ(velocity[1], -i);
    EXPECT_EQ(state.joints.header.stamp.sec, i);
  }
  auto reordered = state;
  std::swap(reordered.joints.name[0], reordered.joints.name[1]);
  reordered.joints.position[1] = 42.0;
  EXPECT_FALSE(state.copy_values_from(reordered));
  EXPECT_DOUBLE_EQ(state.joints.position[1], 10.0);
}

TEST(HardwareFrames, ExchangesCompleteFramesWithPreallocatedStorage)
{
  robot_common::TripleBuffer feedback{ robot_motion_hardware::HardwareState(2) };
  robot_common::TripleBuffer commands{ robot_motion_hardware::HardwareCommand(2) };
  std::array<const double*, 3> state_slots{};
  std::array<const robot_motion_hardware::JointCommand*, 3> command_slots{};
  for(std::size_t i = 0; i < 12; ++i)
  {
    const auto stamp = std::chrono::steady_clock::now();
    const double q = static_cast<double>(i);
    auto& state = feedback.write_buffer();
    auto& command = commands.write_buffer();
    ASSERT_TRUE(state.has_joint_count(2u));
    ASSERT_EQ(command.joints.size(), 2u);
    if(i < state_slots.size())
    {
      state_slots[i] = state.joints.position.data();
      command_slots[i] = command.joints.data();
    }
    state.sequence = i + 1;
    state.stamp = stamp;
    state.joints.position[0] = q;
    state.joints.position[1] = -q;
    state.joints.velocity[0] = 1.0;
    state.joints.velocity[1] = -1.0;
    state.joints.effort[0] = 2.0;
    state.joints.effort[1] = -2.0;
    feedback.publish();
    command.sequence = i + 10;
    command.stamp = stamp;
    command.joints[0] = { q, 0.0, 1.0, 10.0, 0.5 };
    command.joints[1] = { -q, 0.0, -1.0, 20.0, 1.0 };
    commands.publish();

    ASSERT_TRUE(feedback.try_acquire());
    ASSERT_TRUE(commands.try_acquire());
    const auto& sample = feedback.read_buffer();
    const auto& target = commands.read_buffer();
    EXPECT_EQ(sample.joints.position.data(), state_slots[i % state_slots.size()]);
    EXPECT_EQ(target.joints.data(), command_slots[i % command_slots.size()]);
    EXPECT_EQ(sample.sequence, i + 1);
    EXPECT_EQ(target.sequence, i + 10);
    EXPECT_EQ(sample.stamp, stamp);
    EXPECT_EQ(target.stamp, stamp);
    EXPECT_DOUBLE_EQ(sample.joints.position[0], q);
    EXPECT_DOUBLE_EQ(sample.joints.effort[1], -2.0);
    EXPECT_DOUBLE_EQ(target.joints[1].position, -q);
    EXPECT_DOUBLE_EQ(target.joints[0].kp, 10.0);
    EXPECT_DOUBLE_EQ(target.joints[1].kd, 1.0);
  }
}
}  // namespace
