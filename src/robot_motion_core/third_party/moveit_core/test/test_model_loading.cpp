#include <gtest/gtest.h>
#include <moveit/robot_model/robot_model.h>
#include <srdfdom/model.h>
#include <urdf/model.h>

TEST(ModelLoading, ConstructsNamedGroupAndJointBoundsFromXml)
{
  auto urdf = std::make_shared<urdf::Model>();
  ASSERT_TRUE(urdf->initString(R"(
    <robot name="slider">
      <link name="base"/><link name="tool"/>
      <joint name="slide" type="prismatic">
        <parent link="base"/><child link="tool"/><axis xyz="1 0 0"/>
        <limit lower="-0.2" upper="0.4" effort="5" velocity="0.1"/>
      </joint>
    </robot>)"));

  auto srdf = std::make_shared<srdf::Model>();
  ASSERT_TRUE(srdf->initString(*urdf, R"(
    <robot name="slider"><group name="arm"><chain base_link="base" tip_link="tool"/></group></robot>)"));
  const moveit::core::RobotModel model(urdf, srdf);

  EXPECT_EQ(model.getName(), "slider");
  ASSERT_NE(model.getLinkModel("tool"), nullptr);
  const auto* group = model.getJointModelGroup("arm");
  ASSERT_NE(group, nullptr);
  EXPECT_EQ(group->getVariableNames(), std::vector<std::string>{"slide"});
  const auto& bounds = model.getVariableBounds("slide");
  EXPECT_TRUE(bounds.position_bounded_);
  EXPECT_DOUBLE_EQ(bounds.min_position_, -0.2);
  EXPECT_DOUBLE_EQ(bounds.max_position_, 0.4);
}
