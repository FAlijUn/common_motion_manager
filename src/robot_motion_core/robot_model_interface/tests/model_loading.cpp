#include <robot_model_interface/curobo/robot_model.hpp>
#include <robot_model_interface/moveit/robot_model.hpp>

#include <gtest/gtest.h>

#include <algorithm>
#include <array>
#include <stdexcept>

namespace
{
using namespace robot_model_interface;

TEST(ModelLoading, SameBodyAndHandsForBothBackends)
{
  for(const std::string backend : {"moveit", "curobo"})
  {
    for(const std::string tool : {"none", "unitree_g1", "unitree_g1_rubber"})
    {
      SCOPED_TRACE(backend + " / " + tool);
      const auto model = RobotModelFactory::create({backend, "unitree_g1", tool});
      const auto& urdf = model->urdf_model();
      EXPECT_EQ(urdf.getRoot()->name, "base_link");
      EXPECT_EQ(model->dof(), tool == "unitree_g1" ? 43u : 29u);
      const auto& names = model->actuated_joint_names();
      EXPECT_EQ(&names, &model->actuated_joint_names());
      ASSERT_EQ(names.size(), model->dof());
      EXPECT_TRUE(std::is_sorted(names.begin(), names.end()));
      EXPECT_EQ(std::adjacent_find(names.begin(), names.end()), names.end());
      for(const auto& name : names)
      {
        const auto joint = urdf.getJoint(name);
        ASSERT_NE(joint, nullptr) << name;
        EXPECT_FALSE(joint->mimic) << name;
        EXPECT_TRUE(joint->type == urdf::Joint::REVOLUTE || joint->type == urdf::Joint::CONTINUOUS ||
                    joint->type == urdf::Joint::PRISMATIC) << name;
      }
      EXPECT_EQ(urdf.links_.size(), tool == "none" ? 38u : tool == "unitree_g1" ? 54u : 40u);
      for(const std::string side : {"left", "right"})
      {
        const auto wrist = urdf.getLink(side + "_wrist_yaw_link");
        ASSERT_NE(wrist, nullptr);
        EXPECT_NE(wrist->inertial, nullptr);
        EXPECT_EQ(urdf.getLink(side + "_rubber_hand") != nullptr, tool == "unitree_g1_rubber");
        EXPECT_EQ(urdf.getLink(side + "_hand_palm_link") != nullptr, tool == "unitree_g1");
        const auto mount = urdf.getJoint(side + "_hand_palm_joint");
        if(tool == "none")
        {
          EXPECT_EQ(mount, nullptr);
          continue;
        }
        ASSERT_NE(mount, nullptr);
        EXPECT_EQ(mount->parent_link_name, wrist->name);
        EXPECT_EQ(mount->type, urdf::Joint::FIXED);
        EXPECT_DOUBLE_EQ(mount->parent_to_joint_origin_transform.position.x, 0.0415);
        EXPECT_DOUBLE_EQ(mount->parent_to_joint_origin_transform.position.y, side == "left" ? 0.003 : -0.003);
      }
      if(backend == "moveit")
      {
        const auto& native = dynamic_cast<const MoveItRobotModel&>(*model).native_model();
        EXPECT_EQ(native.getLinkModelCount(), urdf.links_.size());
        if(tool == "unitree_g1")
        {
          const auto* palm = native.getLinkModel("left_hand_palm_link");
          ASSERT_NE(palm, nullptr);
          EXPECT_FALSE(palm->getShapes().empty());
        }
      }
      else
      {
        const auto& native = dynamic_cast<const CuRoboRobotModel&>(*model).native_model();
        EXPECT_EQ(native.link_names.size(), urdf.links_.size());
        EXPECT_EQ(native.fixed_transforms.size(), urdf.links_.size());
        EXPECT_EQ(native.link_masses_com.size(), urdf.links_.size());
        EXPECT_EQ(native.joint_limits.size(), model->dof());
        EXPECT_EQ(native.tool_joint_links_offsets.size(), native.tool_frames.size() * model->dof() + 1);
        EXPECT_EQ(native.tool_joint_links_offsets.back(), native.tool_joint_links_data.size());
        EXPECT_FALSE(native.collision_geometry.empty());
        EXPECT_EQ(native.joint_map[0], -1);
        EXPECT_EQ(native.fixed_transforms[0][0], 1.f);
        const auto words = (native.link_names.size() + 31) / 32;
        for(std::size_t i = 1; i < native.link_names.size(); ++i)
        {
          const auto& joint = urdf.getLink(native.link_names[i])->parent_joint;
          ASSERT_LT(static_cast<std::size_t>(native.link_map.at(i)), i);
          EXPECT_EQ(native.link_names.at(native.link_map[i]), joint->parent_link_name);
          EXPECT_TRUE(native.joint_link_influence_words.at(i * words + i / 32) & (1u << (i % 32)));
          EXPECT_TRUE(native.joint_link_influence_words.at(i / 32) & (1u << (i % 32)));
          if(joint->type != urdf::Joint::FIXED)
          {
            EXPECT_EQ(native.joint_names.at(native.joint_map.at(i)), joint->name);
            const auto& limits = native.joint_limits.at(native.joint_map.at(i));
            EXPECT_FLOAT_EQ(limits.lower, joint->limits->lower);
            EXPECT_FLOAT_EQ(limits.upper, joint->limits->upper);
          }
        }
      }
    }
  }
}

TEST(ModelLoading, WorldJointMatchesConfiguredBase)
{
  for(const auto type : {BaseType::kFixed, BaseType::kFloating})
  {
    const bool floating = type == BaseType::kFloating;
    for(const std::string backend : {"moveit", "curobo"})
    {
      SCOPED_TRACE(backend + " / " + robot_config::to_string(type));
      const auto model = RobotModelFactory::create({backend, "unitree_g1", "unitree_g1", type});
      EXPECT_EQ(model->base_type(), type);
      EXPECT_EQ(model->is_floating_base(), floating);
      EXPECT_EQ(model->base_dof(), floating ? 6u : 0u);
      EXPECT_EQ(model->joint_dof(), 43u);
      const auto& names = model->actuated_joint_names();
      EXPECT_EQ(names.size(), 43u);
      EXPECT_EQ(std::find(names.begin(), names.end(), "world_joint"), names.end());
      EXPECT_EQ(model->total_dof(), floating ? 49u : 43u);
      urdf::Model world;
      ASSERT_TRUE(world.initString(model->world_description().urdf_xml));
      EXPECT_EQ(world.getRoot()->name, "world");
      const auto joint = world.getJoint("world_joint");
      ASSERT_NE(joint, nullptr);
      EXPECT_EQ(joint->type, floating ? urdf::Joint::FLOATING : urdf::Joint::FIXED);
      EXPECT_EQ(joint->child_link_name, model->base_link());
      EXPECT_EQ(model->urdf_model().getRoot()->name, "base_link");
      EXPECT_EQ(model->urdf_model().getJoint("world_joint"), nullptr);
      if(backend == "moveit")
      {
        const auto& native = dynamic_cast<const MoveItRobotModel&>(*model).native_model();
        EXPECT_EQ(native.getRootJointName(), "world_joint");
        EXPECT_EQ(native.getRootJoint()->getType(),
                  floating ? moveit::core::JointModel::FLOATING : moveit::core::JointModel::FIXED);
        EXPECT_EQ(native.getVariableCount(), floating ? 50u : 43u);
        EXPECT_EQ(native.getModelFrame(), floating ? "world" : "base_link");
      }
    }
  }
}

TEST(ModelLoading, CuRoboAppliesBasePoseOutsideJointVector)
{
  const CuRoboRobotModel floating({"curobo", "unitree_g1", "none", BaseType::kFloating});
  const curobo::robot::Pose pose{{1, 2, 3}, {0, 0, 0, 1}};
  const auto moved = floating.native_model_at(pose);
  const std::array<float, 12> expected{-1, 0, 0, 1, 0, -1, 0, 2, 0, 0, 1, 3};
  EXPECT_EQ(moved.fixed_transforms.front(), expected);
  EXPECT_EQ(moved.num_dof(), 29u);
  EXPECT_EQ(floating.native_model().fixed_transforms.front()[3], 0);
  EXPECT_THROW(floating.native_model_at({{}, {0, 0, 0, 0}}), std::invalid_argument);
  const CuRoboRobotModel fixed({"curobo", "unitree_g1", "none", BaseType::kFixed});
  EXPECT_THROW(fixed.native_model_at(pose), std::logic_error);
}

TEST(ModelLoading, RejectsUnknownSelections)
{
  EXPECT_THROW(RobotModelFactory::create({"other", "unitree_g1"}), std::invalid_argument);
  EXPECT_THROW(RobotModelFactory::create({"moveit", "missing"}), std::invalid_argument);
  EXPECT_THROW(RobotModelFactory::create({"curobo", "unitree_g1", "missing"}), std::invalid_argument);
}
}  // namespace
