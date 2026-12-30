#include <robot_common/triple_buffer.hpp>
#include <robot_motion_hardware/hardware_command.hpp>
#include <robot_motion_hardware/hardware_state.hpp>

#include <gtest/gtest.h>

#include <array>
#include <limits>

namespace
{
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
    ASSERT_EQ(state.joints.size(), count);
    ASSERT_EQ(command.joints.size(), count);
    for(std::size_t i = 0; i < count; ++i)
    {
      EXPECT_DOUBLE_EQ(state.joints[i].position, 0.0);
      EXPECT_DOUBLE_EQ(state.joints[i].velocity, 0.0);
      EXPECT_DOUBLE_EQ(state.joints[i].effort, 0.0);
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
  EXPECT_TRUE(state.joints[0].valid());
  EXPECT_TRUE(command.joints[0].valid());
  const double invalid = std::numeric_limits<double>::quiet_NaN();
  state.joints[0].position = invalid;
  EXPECT_FALSE(state.joints[0].valid());
  state.joints[0] = { 0.0, invalid, 0.0 };
  EXPECT_FALSE(state.joints[0].valid());
  state.joints[0] = { 0.0, 0.0, std::numeric_limits<double>::infinity() };
  EXPECT_FALSE(state.joints[0].valid());
  command.joints[0].kd = -1.0;
  EXPECT_FALSE(command.joints[0].valid());
}

TEST(HardwareFrames, ExchangesCompleteFramesWithPreallocatedStorage)
{
  robot_common::TripleBuffer feedback{ robot_motion_hardware::HardwareState(2) };
  robot_common::TripleBuffer commands{ robot_motion_hardware::HardwareCommand(2) };
  std::array<const robot_motion_hardware::JointState*, 3> state_slots{};
  std::array<const robot_motion_hardware::JointCommand*, 3> command_slots{};
  for(std::size_t i = 0; i < 12; ++i)
  {
    const auto stamp = std::chrono::steady_clock::now();
    const double q = static_cast<double>(i);
    auto& state = feedback.write_buffer();
    auto& command = commands.write_buffer();
    ASSERT_EQ(state.joints.size(), 2u);
    ASSERT_EQ(command.joints.size(), 2u);
    if(i < state_slots.size())
    {
      state_slots[i] = state.joints.data();
      command_slots[i] = command.joints.data();
    }
    state.sequence = i + 1;
    state.stamp = stamp;
    state.joints[0] = { q, 1.0, 2.0 };
    state.joints[1] = { -q, -1.0, -2.0 };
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
    EXPECT_EQ(sample.joints.data(), state_slots[i % state_slots.size()]);
    EXPECT_EQ(target.joints.data(), command_slots[i % command_slots.size()]);
    EXPECT_EQ(sample.sequence, i + 1);
    EXPECT_EQ(target.sequence, i + 10);
    EXPECT_EQ(sample.stamp, stamp);
    EXPECT_EQ(target.stamp, stamp);
    EXPECT_DOUBLE_EQ(sample.joints[0].position, q);
    EXPECT_DOUBLE_EQ(sample.joints[1].effort, -2.0);
    EXPECT_DOUBLE_EQ(target.joints[1].position, -q);
    EXPECT_DOUBLE_EQ(target.joints[0].kp, 10.0);
    EXPECT_DOUBLE_EQ(target.joints[1].kd, 1.0);
  }
}
}  // namespace
