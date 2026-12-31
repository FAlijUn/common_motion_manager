#include <robot_common/robot_state_reader.hpp>
#include <robot_common/triple_buffer.hpp>

#include <gtest/gtest.h>

#include <limits>

namespace
{
class TestReader final : public robot_common::RobotStateReader
{
public:
  explicit TestReader(std::vector<std::string> names) : RobotStateReader(std::move(names)), frames(make_state())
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
    EXPECT_EQ(state.joints.position, std::vector<double>(count));
    EXPECT_EQ(state.joints.velocity, std::vector<double>(count));
    EXPECT_EQ(state.joints.effort, std::vector<double>(count));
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
  auto state = reader.make_state();
  EXPECT_EQ(state.joints.name, reader.joint_names());
  const auto* storage = state.joints.position.data();
  const auto elbow = reader.joint_index("elbow");
  EXPECT_FALSE(reader.try_read(state));
  const auto stamp = std::chrono::steady_clock::now();
  for(std::uint64_t i = 1; i <= 8; ++i)
  {
    auto& frame = source.frames.write_buffer();
    frame.sequence = i;
    frame.stamp = stamp;
    frame.joints.header.stamp.sec = i;
    frame.joints.position[0] = -0.3;
    frame.joints.position[1] = static_cast<double>(i);
    frame.joints.velocity[1] = -0.5;
    frame.joints.effort[1] = 1.5;
    source.frames.publish();
  }
  robot_common::RobotState wrong_size(1);
  EXPECT_FALSE(reader.try_read(wrong_size));
  ASSERT_TRUE(reader.try_read(state));
  EXPECT_EQ(state.joints.position.data(), storage);
  EXPECT_EQ(state.sequence, 8u);
  EXPECT_EQ(state.joints.header.stamp.sec, 8);
  EXPECT_EQ(state.stamp, stamp);
  EXPECT_DOUBLE_EQ(state.joints.position[0], -0.3);
  EXPECT_DOUBLE_EQ(state.joints.position[elbow], 8.0);
  EXPECT_DOUBLE_EQ(state.joints.velocity[elbow], -0.5);
  EXPECT_DOUBLE_EQ(state.joints.effort[elbow], 1.5);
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
  first.joints.position[0] = 0.25;
  reader.frames.publish();
  ASSERT_TRUE(reader.try_read(state));

  auto& incomplete = reader.frames.write_buffer();
  incomplete.joints.velocity.resize(1);
  reader.frames.publish();
  EXPECT_FALSE(reader.try_read(state));

  const double nan = std::numeric_limits<double>::quiet_NaN();
  const double inf = std::numeric_limits<double>::infinity();
  for(const auto invalid : { 0, 1, 2 })
  {
    auto& frame = reader.frames.write_buffer();
    frame = reader.make_state();
    frame.sequence = 2;
    frame.joints.position[0] = 1.0;
    frame.joints.position[1] = invalid == 0 ? nan : 0;
    frame.joints.velocity[1] = invalid == 1 ? inf : 0;
    frame.joints.effort[1] = invalid == 2 ? -inf : 0;
    reader.frames.publish();
    EXPECT_FALSE(reader.try_read(state));
    EXPECT_EQ(state.sequence, 1u);
    EXPECT_EQ(state.stamp, stamp);
    EXPECT_DOUBLE_EQ(state.joints.position[0], 0.25);
  }
}

TEST(RobotStateReader, RejectsReorderedOrIncompleteJointArrays)
{
  TestReader reader({ "a", "b" });
  auto output = reader.make_state();
  output.joints.position[0] = 3.0;
  for(int field = 0; field < 4; ++field)
  {
    auto& frame = reader.frames.write_buffer();
    frame = reader.make_state();
    if(field == 0)
    {
      std::swap(frame.joints.name[0], frame.joints.name[1]);
    }
    else if(field == 1)
    {
      frame.joints.position.clear();
    }
    else if(field == 2)
    {
      frame.joints.velocity.pop_back();
    }
    else
    {
      frame.joints.effort.push_back(1);
    }
    reader.frames.publish();
    EXPECT_FALSE(reader.try_read(output));
    EXPECT_DOUBLE_EQ(output.joints.position[0], 3.0);
  }
}
}  // namespace
