#include <robot_mujoco_model/mujoco_model.hpp>

#include <gtest/gtest.h>

#include <cmath>
#include <stdexcept>

namespace
{
TEST(MujocoModel, LoadsConfiguredGeometryAndStepsWithGravityAndContacts)
{
  for(const std::string tool : {"none", "unitree_g1", "unitree_g1_rubber"})
  {
    SCOPED_TRACE(tool);
    const auto robot = robot_model_interface::RobotModelFactory::create(
        {tool == "none" ? "moveit" : "curobo", "unitree_g1", tool, robot_model_interface::BaseType::kFloating});
    robot_mujoco_model::MujocoModel scene(robot->world_description());
    const auto& model = scene.model();
    EXPECT_EQ(model.nsensor, 0);
    ASSERT_EQ(model.nv, robot->total_dof());
    ASSERT_EQ(model.nq, robot->joint_dof() + 7);
    const int base = mj_name2id(&model, mjOBJ_BODY, robot->base_link().c_str());
    ASSERT_GT(base, 0);
    EXPECT_EQ(model.body_parentid[base], 0);
    ASSERT_EQ(model.body_jntnum[base], 1);
    const int base_joint = model.body_jntadr[base];
    ASSERT_EQ(model.jnt_type[base_joint], mjJNT_FREE);
    const int base_z = model.jnt_qposadr[base_joint] + 2;
    const double initial_height = scene.data().qpos[base_z];
    EXPECT_EQ(model.nmesh, tool == "none" ? 33 : tool == "unitree_g1" ? 49 : 35);
    EXPECT_EQ(model.opt.disableflags & (mjDSBL_GRAVITY | mjDSBL_CONTACT), 0);
    EXPECT_LT(model.opt.gravity[2], 0);
    for(const std::string foot : {"left_ankle_roll_link", "right_ankle_roll_link"})
    {
      const int body = mj_name2id(&model, mjOBJ_BODY, foot.c_str());
      ASSERT_GE(body, 0);
      bool touching_ground = false;
      for(int i = 0; i < scene.data().ncon; ++i)
      {
        const auto& contact = scene.data().contact[i];
        for(int side : {0, 1})
        {
          touching_ground |= model.geom_type[contact.geom[side]] == mjGEOM_PLANE &&
                             model.geom_bodyid[contact.geom[1 - side]] == body;
        }
      }
      EXPECT_TRUE(touching_ground) << foot;
    }
    for(const auto& [name, joint] : robot->urdf_model().joints_)
    {
      if(joint->type != urdf::Joint::FIXED)
      {
        EXPECT_GE(mj_name2id(&model, mjOBJ_JOINT, name.c_str()), 0) << name;
      }
    }
    for(const auto& [name, link] : robot->urdf_model().links_)
    {
      if(!link->visual) continue;
      const int body = mj_name2id(&model, mjOBJ_BODY, name.c_str());
      ASSERT_GE(body, 0) << name;
      bool visible = false;
      for(int i = model.body_geomadr[body]; i < model.body_geomadr[body] + model.body_geomnum[body]; ++i)
      {
        visible |= model.geom_rgba[4 * i + 3] > 0;
      }
      EXPECT_TRUE(visible) << name;
    }
    for(int i = 0; i < 1000; ++i) scene.step();
    EXPECT_LT(scene.data().qpos[base_z], initial_height - 0.01);
    EXPECT_NEAR(scene.data().time, 1000 * model.opt.timestep, 1e-8);
    for(int i = 0; i < model.nv; ++i) EXPECT_TRUE(std::isfinite(scene.data().qvel[i]));
    for(const auto& warning : scene.data().warning) EXPECT_EQ(warning.number, 0);
  }
}

TEST(MujocoModel, FixedBaseRemainsAttachedToWorld)
{
  const auto robot = robot_model_interface::RobotModelFactory::create(
      {"moveit", "unitree_g1", "none", robot_model_interface::BaseType::kFixed});
  robot_mujoco_model::MujocoModel scene(robot->world_description());
  const auto& model = scene.model();
  EXPECT_EQ(model.nv, robot->joint_dof());
  EXPECT_EQ(model.nq, model.nv);
  const int base = mj_name2id(&model, mjOBJ_BODY, robot->base_link().c_str());
  ASSERT_GT(base, 0);
  EXPECT_EQ(model.body_weldid[base], 0);
  EXPECT_EQ(model.body_jntnum[base], 0);
  EXPECT_GT(scene.data().ncon, 0);
}

TEST(MujocoModel, AttachesImusToUrdfFramesAndMeasuresWaistMotion)
{
  const auto robot = robot_model_interface::RobotModelFactory::create(
      {"moveit", "unitree_g1", "none", robot_model_interface::BaseType::kFixed});
  const std::vector<std::string> frames{"imu_in_pelvis", "imu_in_torso"};
  robot_mujoco_model::MujocoModel scene(robot->world_description(), frames);
  const auto& model = scene.model();
  auto& data = scene.data();
  ASSERT_EQ(model.nsensor, 6);
  ASSERT_EQ(model.nsensordata, 20);
  const int waist = mj_name2id(&model, mjOBJ_JOINT, "waist_yaw_joint");
  ASSERT_GE(waist, 0);
  data.qpos[model.jnt_qposadr[waist]] = 0.4;
  data.qvel[model.jnt_dofadr[waist]] = 0.7;
  mj_forward(&model, &data);

  for(const auto& frame : frames)
  {
    SCOPED_TRACE(frame);
    const int site = mj_name2id(&model, mjOBJ_SITE, frame.c_str());
    const int body = mj_name2id(&model, mjOBJ_BODY, frame.c_str());
    ASSERT_GE(site, 0);
    ASSERT_GT(body, 0);
    EXPECT_EQ(model.site_bodyid[site], body);
    const auto& offset = robot->urdf_model().getLink(frame)->parent_joint->parent_to_joint_origin_transform.position;
    EXPECT_NEAR(model.body_pos[3 * body], offset.x, 1e-9);
    EXPECT_NEAR(model.body_pos[3 * body + 1], offset.y, 1e-9);
    EXPECT_NEAR(model.body_pos[3 * body + 2], offset.z, 1e-9);
    EXPECT_DOUBLE_EQ(mju_norm3(model.site_pos + 3 * site), 0.0);

    const int quat = mj_name2id(&model, mjOBJ_SENSOR, (frame + "_framequat").c_str());
    const int gyro = mj_name2id(&model, mjOBJ_SENSOR, (frame + "_gyro").c_str());
    const int accel = mj_name2id(&model, mjOBJ_SENSOR, (frame + "_accelerometer").c_str());
    for(const int sensor : {quat, gyro, accel})
    {
      ASSERT_GE(sensor, 0);
      EXPECT_EQ(model.sensor_objtype[sensor], mjOBJ_SITE);
      EXPECT_EQ(model.sensor_objid[sensor], site);
      ASSERT_EQ(model.sensor_dim[sensor], sensor == quat ? 4 : 3);
    }
    const bool torso = frame == "imu_in_torso";
    const auto* orientation = data.sensordata + model.sensor_adr[quat];
    EXPECT_NEAR(std::abs(orientation[0]), torso ? std::cos(0.2) : 1.0, 1e-8);
    EXPECT_NEAR(std::abs(orientation[3]), torso ? std::sin(0.2) : 0.0, 1e-8);
    EXPECT_NEAR(data.sensordata[model.sensor_adr[gyro] + 2], torso ? 0.7 : 0.0, 1e-8);
    if(!torso)
    {
      EXPECT_NEAR(data.sensordata[model.sensor_adr[accel] + 2], -model.opt.gravity[2], 1e-8);
    }
  }
}

TEST(MujocoModel, OnlyCreatesSelectedImus)
{
  const auto robot = robot_model_interface::RobotModelFactory::create({"moveit", "unitree_g1"});
  const auto description = robot->world_description();
  const robot_mujoco_model::MujocoModel scene(description, {"imu_in_torso"});
  EXPECT_EQ(scene.model().nsensor, 3);
  EXPECT_GE(mj_name2id(&scene.model(), mjOBJ_SENSOR, "imu_in_torso_gyro"), 0);
  EXPECT_EQ(mj_name2id(&scene.model(), mjOBJ_SENSOR, "imu_in_pelvis_gyro"), -1);
  EXPECT_THROW(robot_mujoco_model::MujocoModel(description, {"imu_in_torso", "imu_in_torso"}), std::invalid_argument);
}

TEST(MujocoModel, RejectsBadInput)
{
  EXPECT_THROW(robot_mujoco_model::MujocoModel({{}, "<broken/>", "bad"}), std::invalid_argument);
  EXPECT_THROW(robot_mujoco_model::MujocoModel({{}, R"(<robot name="bad"><link name="base"><visual>
    <geometry><mesh filename="missing.stl"/></geometry></visual></link></robot>)", "bad"}), std::runtime_error);
}
}  // namespace
