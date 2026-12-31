#include <robot_meta_task/joint_motion.hpp>

#include <gtest/gtest.h>

#include <limits>

namespace
{
class Channels final : public robot_common::RobotStateReader, public robot_common::MotionTargetPublisher
{
public:
  Channels() : RobotStateReader({ "wrist", "knee", "elbow" }, { "imu_in_pelvis" })
  {
  }

  const std::vector<robot_common::MotionTarget>& layout() const noexcept override
  {
    return groups;
  }

  bool publish(const std::vector<robot_common::MotionTarget>& targets) override
  {
    published = targets;
    return true;
  }

  std::vector<robot_common::MotionTarget> groups{ { "arm", { { "elbow" }, { "wrist" } } }, { "leg", { { "knee" } } } };
  std::vector<robot_common::MotionTarget> published;
  robot_common::RobotState frame = make_state();
  bool pending{};

private:
  const robot_common::RobotState* try_acquire() noexcept override
  {
    if(!pending)
    {
      return nullptr;
    }
    pending = false;
    return &frame;
  }
};

class JointMotionTest : public testing::Test
{
protected:
  void SetUp() override
  {
    resources.connect_robot_state(channels);
    resources.connect_motion_targets(channels);
  }

  std::shared_ptr<Channels> channels = std::make_shared<Channels>();
  robot_meta_task::TaskResources resources;
  robot_meta_task::JointGroupTarget arm{ "arm", { { "elbow", 0.3, 15.0, 1.5, 2.0, -0.5 }, { "wrist", -0.1 } } };
  robot_meta_task::JointGroupTarget leg{ "leg", { { "knee", 0.7 } } };
};

TEST_F(JointMotionTest, TaskResourcesCachesImuFeedbackAlongsideJoints)
{
  auto& imu = channels->frame.imus.at(0);
  imu.linear_acceleration.z = 9.81;
  imu.linear_acceleration_covariance[0] = 0.0;
  channels->pending = true;
  const auto* state = resources.read_state();
  ASSERT_NE(state, nullptr);
  ASSERT_EQ(state->imus.size(), 1u);
  EXPECT_EQ(state->imus[0].header.frame_id, "imu_in_pelvis");
  EXPECT_EQ(state->joints.name, channels->joint_names());
  imu.linear_acceleration.z = 8.0;
  EXPECT_DOUBLE_EQ(resources.read_state()->imus[0].linear_acceleration.z, 9.81);
  channels->pending = true;
  EXPECT_DOUBLE_EQ(resources.read_state()->imus[0].linear_acceleration.z, 8.0);
}

TEST_F(JointMotionTest, CapturesAndChecksInCommandOrderAgainstCachedWholeRobotFeedback)
{
  robot_meta_task::JointMotion motion(resources, arm, std::chrono::seconds(5));
  auto initial = arm.joints;
  EXPECT_THROW(motion.capture_positions(initial), std::runtime_error);
  EXPECT_FALSE(motion.settled(arm.joints, 0.01, 0.05));
  auto& frame = channels->frame;
  frame.joints.position = { -0.1, 0.9, 0.3 };
  frame.joints.velocity = { 0.0, 3.0, -0.5 };
  frame.joints.effort = { 1.0, 2.0, 3.0 };
  frame.stamp = std::chrono::steady_clock::now();
  channels->pending = true;
  motion.capture_positions(initial);
  EXPECT_DOUBLE_EQ(initial[0].position, 0.3);
  EXPECT_DOUBLE_EQ(initial[1].position, -0.1);
  EXPECT_DOUBLE_EQ(initial[0].kp, 15.0);
  EXPECT_DOUBLE_EQ(initial[0].velocity, 0.0);
  EXPECT_DOUBLE_EQ(initial[0].effort, 0.0);
  EXPECT_TRUE(motion.settled(arm.joints, 0.01, 0.05));
  frame.joints.velocity[0] = 0.06;
  channels->pending = true;
  EXPECT_FALSE(motion.settled(arm.joints, 0.01, 0.05));
  frame.joints.velocity[0] = 0.0;
  frame.joints.position[2] += 0.02;
  channels->pending = true;
  EXPECT_FALSE(motion.settled(arm.joints, 0.01, 0.05));
  frame.joints.position[2] = 0.3;
  frame.stamp -= std::chrono::seconds(10);
  channels->pending = true;
  EXPECT_FALSE(motion.settled(arm.joints, 0.01, 0.05));
  EXPECT_THROW(motion.capture_positions(initial), std::runtime_error);
}

TEST_F(JointMotionTest, StagesAllFieldsAndClearsOnlyTheCanceledGroup)
{
  robot_meta_task::JointMotion upper(resources, arm);
  robot_meta_task::JointMotion lower(resources, leg);
  upper.command(arm.joints);
  EXPECT_TRUE(channels->published.empty());
  ASSERT_TRUE(resources.publish());
  ASSERT_EQ(channels->published.size(), 1u);
  const auto& elbow = channels->published.front().joints.at(0);
  EXPECT_EQ(elbow.name, "elbow");
  EXPECT_DOUBLE_EQ(elbow.position, 0.3);
  EXPECT_DOUBLE_EQ(elbow.velocity, -0.5);
  EXPECT_DOUBLE_EQ(elbow.effort, 2.0);
  EXPECT_DOUBLE_EQ(elbow.kp, 15.0);
  EXPECT_DOUBLE_EQ(elbow.kd, 1.5);

  upper.command(arm.joints);
  lower.command(leg.joints);
  upper.clear();
  ASSERT_TRUE(resources.publish());
  ASSERT_EQ(channels->published.size(), 2u);
  EXPECT_EQ(channels->published[0].controller, "leg");
  EXPECT_DOUBLE_EQ(channels->published[0].joints.at(0).position, 0.7);
  EXPECT_EQ(channels->published[1].controller, "arm");
  ASSERT_EQ(channels->published[1].joints.size(), 2u);
  for(const auto& joint : channels->published[1].joints)
  {
    EXPECT_DOUBLE_EQ(joint.position, 0.0);
    EXPECT_DOUBLE_EQ(joint.velocity, 0.0);
    EXPECT_DOUBLE_EQ(joint.effort, 0.0);
    EXPECT_DOUBLE_EQ(joint.kp, 0.0);
    EXPECT_DOUBLE_EQ(joint.kd, 0.0);
  }
  EXPECT_FALSE(resources.publish());
}

TEST_F(JointMotionTest, ZerosOnlyThePendingFrameBeforeFinalPublication)
{
  robot_meta_task::JointMotion upper(resources, arm);
  EXPECT_FALSE(resources.has_motion_targets());
  upper.command(arm.joints);
  ASSERT_TRUE(resources.has_motion_targets());
  resources.zero_pending_targets();
  ASSERT_TRUE(resources.publish());
  ASSERT_EQ(channels->published.size(), 1u);
  const auto& joint = channels->published.front().joints.at(0);
  EXPECT_EQ(joint.name, "elbow");
  EXPECT_EQ(joint.position, 0);
  EXPECT_EQ(joint.velocity, 0);
  EXPECT_EQ(joint.effort, 0);
  EXPECT_EQ(joint.kp, 0);
  EXPECT_EQ(joint.kd, 0);
  EXPECT_FALSE(resources.has_motion_targets());
  upper.command(arm.joints);
  ASSERT_TRUE(resources.publish());
  EXPECT_EQ(channels->published.front().joints.at(0).kp, arm.joints.front().kp);
}

TEST_F(JointMotionTest, RejectsMismatchedBindingsAndInvalidatesIndicesOnReconnect)
{
  auto invalid = arm;
  invalid.controller = "inactive";
  EXPECT_THROW(robot_meta_task::JointMotion(resources, invalid), std::invalid_argument);
  invalid = arm;
  std::swap(invalid.joints[0], invalid.joints[1]);
  EXPECT_THROW(robot_meta_task::JointMotion(resources, invalid), std::invalid_argument);
  invalid.joints.pop_back();
  EXPECT_THROW(robot_meta_task::JointMotion(resources, invalid), std::invalid_argument);

  robot_meta_task::JointMotion motion(resources, arm);
  invalid = arm;
  invalid.joints[0].effort = std::numeric_limits<double>::infinity();
  EXPECT_THROW(motion.command(invalid.joints), std::invalid_argument);
  EXPECT_FALSE(resources.publish());
  motion.command(arm.joints);
  resources.connect_robot_state(std::make_shared<Channels>());
  EXPECT_FALSE(resources.publish());
  EXPECT_THROW(motion.capture_positions(arm.joints), std::logic_error);
  EXPECT_THROW(motion.command(arm.joints), std::logic_error);
  robot_meta_task::JointMotion rebound(resources, arm);
  resources.connect_motion_targets(std::make_shared<Channels>());
  EXPECT_THROW(rebound.clear(), std::logic_error);
}
}  // namespace
