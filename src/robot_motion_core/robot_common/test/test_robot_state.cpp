#include <robot_common/robot_state_reader.hpp>
#include <robot_common/triple_buffer.hpp>

#include <gtest/gtest.h>

#include <limits>

namespace
{
class TestReader final : public robot_common::RobotStateReader
{
public:
  explicit TestReader(std::vector<std::string> names)
    : RobotStateReader(std::move(names)), frames(robot_common::RobotState(joint_names().size()))
  {
  }

  robot_common::TripleBuffer<robot_common::RobotState> frames;

private:
  const robot_common::RobotState* try_acquire() noexcept override
  {
    return frames.try_acquire() ? &frames.read_buffer() : nullptr;
  }
};

TEST(RobotState, InitializesStorageForDifferentModels)
{
  for(const std::size_t count : { 1u, 7u, 29u, 43u })
  {
    const robot_common::RobotState state(count);
    EXPECT_EQ(state.sequence, 0u);
    EXPECT_EQ(state.stamp, std::chrono::steady_clock::time_point{});
    ASSERT_EQ(state.joints.size(), count);
    for(const auto& joint : state.joints)
    {
      EXPECT_DOUBLE_EQ(joint.position, 0.0);
      EXPECT_DOUBLE_EQ(joint.velocity, 0.0);
      EXPECT_DOUBLE_EQ(joint.effort, 0.0);
    }
  }
}

TEST(RobotState, StalenessDependsOnThePublicationStampAndTaskTimeout)
{
  robot_common::RobotState state(1);
  state.stamp = std::chrono::steady_clock::now() - std::chrono::seconds(5);
  EXPECT_TRUE(state.is_stale(std::chrono::milliseconds(100)));
  EXPECT_FALSE(state.is_stale(std::chrono::seconds(60)));
}

TEST(RobotStateReader, PreservesModelOrderAndRejectsAmbiguousNames)
{
  const std::vector<std::string> names{ "slide", "elbow", "finger" };
  TestReader reader(names);
  EXPECT_EQ(reader.joint_names(), names);
  EXPECT_EQ(reader.joint_index("slide"), 0u);
  EXPECT_EQ(reader.joint_index("finger"), 2u);
  EXPECT_THROW(reader.joint_index("missing"), std::out_of_range);
  EXPECT_THROW(TestReader({ "slide", "" }), std::invalid_argument);
  EXPECT_THROW(TestReader({ "slide", "slide" }), std::invalid_argument);
}

TEST(RobotStateReader, CopiesOnlyFreshCompleteSnapshotsIntoCallerStorage)
{
  TestReader source({ "shoulder", "elbow" });
  robot_common::RobotStateReader& reader = source;
  robot_common::RobotState state(reader.joint_names().size());
  const auto* storage = state.joints.data();
  const auto elbow = reader.joint_index("elbow");
  EXPECT_FALSE(reader.try_read(state));
  const auto stamp = std::chrono::steady_clock::now();
  for(std::uint64_t i = 1; i <= 8; ++i)
  {
    auto& frame = source.frames.write_buffer();
    frame.sequence = i;
    frame.stamp = stamp;
    frame.joints[0] = { -0.3, 0.2, 0.1 };
    frame.joints[1] = { static_cast<double>(i), -0.5, 1.5 };
    source.frames.publish();
  }
  robot_common::RobotState wrong_size(1);
  EXPECT_FALSE(reader.try_read(wrong_size));
  ASSERT_TRUE(reader.try_read(state));
  EXPECT_EQ(state.joints.data(), storage);
  EXPECT_EQ(state.sequence, 8u);
  EXPECT_EQ(state.stamp, stamp);
  EXPECT_DOUBLE_EQ(state.joints[0].position, -0.3);
  EXPECT_DOUBLE_EQ(state.joints[elbow].position, 8.0);
  EXPECT_DOUBLE_EQ(state.joints[elbow].velocity, -0.5);
  EXPECT_DOUBLE_EQ(state.joints[elbow].effort, 1.5);
  EXPECT_FALSE(reader.try_read(state));
  EXPECT_EQ(state.sequence, 8u);
}

TEST(RobotStateReader, InvalidFramesLeaveTheLastGoodSnapshotIntact)
{
  TestReader reader({ "arm", "gripper" });
  robot_common::RobotState state(2);
  const auto stamp = std::chrono::steady_clock::now();
  auto& first = reader.frames.write_buffer();
  first.sequence = 1;
  first.stamp = stamp;
  first.joints[0].position = 0.25;
  reader.frames.publish();
  ASSERT_TRUE(reader.try_read(state));

  auto& incomplete = reader.frames.write_buffer();
  incomplete.joints.resize(1);
  reader.frames.publish();
  EXPECT_FALSE(reader.try_read(state));

  const double nan = std::numeric_limits<double>::quiet_NaN();
  const double inf = std::numeric_limits<double>::infinity();
  for(const robot_common::JointState invalid : { robot_common::JointState{ nan, 0, 0 }, { 0, inf, 0 }, { 0, 0, -inf } })
  {
    auto& frame = reader.frames.write_buffer();
    frame = robot_common::RobotState(2);
    frame.sequence = 2;
    frame.joints[0].position = 1.0;
    frame.joints[1] = invalid;
    reader.frames.publish();
    EXPECT_FALSE(reader.try_read(state));
    EXPECT_EQ(state.sequence, 1u);
    EXPECT_EQ(state.stamp, stamp);
    EXPECT_DOUBLE_EQ(state.joints[0].position, 0.25);
  }
}
}  // namespace
