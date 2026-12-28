// SPDX-License-Identifier: Apache-2.0
#include <curobo_robot_runtime/kinematics_params.h>
#include <gtest/gtest.h>

#include <cmath>
#include <stdexcept>

namespace curobo::robot {
namespace {

const std::string robot = R"(
<robot name="branched">
  <link name="base"/>
  <link name="finger">
    <collision><geometry><sphere radius="0.02"/></geometry></collision>
  </link>
  <link name="tip">
    <inertial>
      <origin xyz="0.1 0.2 0.3"/><mass value="2"/>
      <inertia ixx="1" ixy="0" ixz="0" iyy="1" iyz="0" izz="1"/>
    </inertial>
    <collision>
      <origin xyz="0 1 0"/>
      <geometry><mesh filename="package://hand/tip.stl" scale="1 2 3"/></geometry>
    </collision>
  </link>
  <link name="driver"/>
  <joint name="a_follower" type="prismatic">
    <parent link="base"/><child link="finger"/><axis xyz="0 -1 0"/>
    <limit lower="-1" upper="1" effort="20" velocity="5"/>
    <mimic joint="z_driver" multiplier="-2" offset="0.1"/>
  </joint>
  <joint name="fixed" type="fixed">
    <parent link="finger"/><child link="tip"/>
    <origin xyz="1 2 3" rpy="0 0 1.5707963267948966"/>
  </joint>
  <joint name="z_driver" type="prismatic">
    <parent link="base"/><child link="driver"/><axis xyz="1 0 0"/>
    <limit lower="-0.3" upper="0.3" effort="10" velocity="2"/>
  </joint>
</robot>)";

TEST(KinematicsParams, BuildsIndependentJointsAndMimicAcrossBranches) {
  const auto model = KinematicsParams::from_urdf_string(robot);
  EXPECT_EQ(model.num_dof(), 1u);
  EXPECT_EQ(model.joint_names.at(0), "z_driver");
  EXPECT_EQ(model.joint_map, (std::vector<int16_t>{-1, 0, -1, 0}));
  EXPECT_EQ(model.joint_map_type, (std::vector<int8_t>{-1, 1, -1, 0}));
  EXPECT_EQ(model.joint_offset_map.at(1), (std::array<float, 2>{2, -0.1f}));
  const auto& limit = model.joint_limits.at(0);
  EXPECT_FLOAT_EQ(limit.lower, -0.3f);
  EXPECT_FLOAT_EQ(limit.upper, 0.3f);
  EXPECT_FLOAT_EQ(limit.velocity, 2);
  EXPECT_FLOAT_EQ(limit.effort, 10);
  EXPECT_EQ(model.link_map, (std::vector<int16_t>{0, 0, 1, 0}));
  EXPECT_EQ(model.tool_frames, (std::vector<std::string>{"tip", "driver"}));
  EXPECT_EQ(model.link_chain_data, (std::vector<int16_t>{0, 0, 1, 0, 1, 2, 0, 3}));
  EXPECT_EQ(model.link_chain_offsets, (std::vector<int16_t>{0, 1, 3, 6, 8}));
  EXPECT_EQ(model.joint_links_data, (std::vector<int16_t>{1, 3}));
  EXPECT_EQ(model.joint_links_offsets, (std::vector<int16_t>{0, 2}));
  EXPECT_EQ(model.joint_link_influence_words, (std::vector<uint32_t>{15, 6, 4, 8}));
}

TEST(KinematicsParams, SelectsToolContributorsInCallerOrder) {
  const auto model = KinematicsParams::from_urdf_string(robot, {"driver", "base", "tip"});
  EXPECT_EQ(model.tool_frame_map, (std::vector<int16_t>{3, 0, 2}));
  EXPECT_EQ(model.tool_joint_links_data, (std::vector<int16_t>{3, 1}));
  EXPECT_EQ(model.tool_joint_links_offsets, (std::vector<int16_t>{0, 1, 1, 2}));
}

TEST(KinematicsParams, OwnsGeometryMassAndFixedTransforms) {
  const auto model = KinematicsParams::from_urdf_string(robot);
  const auto& transform = model.fixed_transforms.at(2);
  EXPECT_NEAR(transform[1], -1.f, 1e-6);
  EXPECT_NEAR(transform[4], 1.f, 1e-6);
  EXPECT_FLOAT_EQ(transform[3], 1);
  EXPECT_FLOAT_EQ(transform[7], 2);
  EXPECT_FLOAT_EQ(transform[11], 3);
  EXPECT_EQ(model.link_masses_com.at(2), (std::array<float, 4>{0.1f, 0.2f, 0.3f, 2}));
  ASSERT_EQ(model.collision_geometry.size(), 2u);
  EXPECT_FLOAT_EQ(std::get<Sphere>(model.collision_geometry[0].geometry).radius, 0.02f);
  const auto& mesh = std::get<MeshReference>(model.collision_geometry[1].geometry);
  EXPECT_EQ(model.collision_geometry[1].link_index, 2);
  EXPECT_EQ(mesh.filename, "package://hand/tip.stl");
  EXPECT_EQ(mesh.scale, (std::array<float, 3>{1, 2, 3}));
  EXPECT_FLOAT_EQ(mesh.pose.position[1], 1);
}

TEST(KinematicsParams, RejectsInvalidModelsAndTools) {
  EXPECT_THROW(KinematicsParams::from_urdf_string("<invalid/>"), std::invalid_argument);
  EXPECT_THROW(KinematicsParams::from_urdf_string(robot, {"unknown"}), std::invalid_argument);
  EXPECT_THROW(KinematicsParams::from_urdf_string(robot, {"tip", "tip"}), std::invalid_argument);
  for (const auto& source : {"a_follower", "missing", "fixed"}) {
    auto xml = robot;
    xml.replace(xml.find("z_driver"), 8, source);
    EXPECT_THROW(KinematicsParams::from_urdf_string(xml), std::invalid_argument);
  }
}

}  // namespace
}  // namespace curobo::robot
