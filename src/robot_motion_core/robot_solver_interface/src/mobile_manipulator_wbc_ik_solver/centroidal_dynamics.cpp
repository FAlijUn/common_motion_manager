#include <mobile_manipulator_wbc_ik_solver/centroidal_dynamics.hpp>

#include <urdf/model.h>
#include <Eigen/Cholesky>
#include <algorithm>
#include <cmath>
#include <stdexcept>

namespace robot_solver_interface
{
namespace
{
using Vec = Eigen::Vector3d;
using Mat = Eigen::Matrix3d;
using Index = Eigen::Index;

Vec vector(const urdf::Vector3& v)
{
  return { v.x, v.y, v.z };
}

Mat rotation(const urdf::Rotation& r)
{
  return Eigen::Quaterniond(r.w, r.x, r.y, r.z).normalized().toRotationMatrix();
}
}  // namespace

struct CentroidalDynamics::Body
{
  Index parent{ -1 }, input{ -1 }, column{ -1 };
  bool revolute{ false };
  double scale{ 1. }, offset{ 0. }, mass{ 0. };
  Vec origin{ Vec::Zero() }, axis{ Vec::Zero() }, local_com{ Vec::Zero() };
  Mat joint_rotation{ Mat::Identity() }, inertia{ Mat::Zero() };

  // Joint origin and twist, with bias accelerations for zero coordinate acceleration.
  Mat R{ Mat::Identity() };
  Vec p{ Vec::Zero() }, direction{ Vec::Zero() }, v{ Vec::Zero() }, omega{ Vec::Zero() };
  Vec a{ Vec::Zero() }, alpha{ Vec::Zero() }, com{ Vec::Zero() };
};

CentroidalDynamics::~CentroidalDynamics() = default;

CentroidalDynamics::CentroidalDynamics(const robot_kinematics_interface::KinematicsInterface& kin,
                                       const std::string& urdf_xml, std::array<Index, 3> base_indices,
                                       const CentroidalConfig& config)
  : full_size_(kin.full_joint_names().size()), base_indices_(base_indices), config_(config)
{
  if(!config.support_min.allFinite() || !config.support_max.allFinite() || !std::isfinite(config.margin) ||
     config.margin < 0. || ((config.support_max - config.support_min).array() <= 2. * config.margin).any() ||
     !(config.min_normal_force_ratio > 0. && config.min_normal_force_ratio <= 1.))
  {
    throw std::invalid_argument("Invalid WBC centroidal support bounds, margin or normal force ratio");
  }
  urdf::Model robot;
  if(!robot.initString(urdf_xml))
  {
    throw std::invalid_argument("Invalid WBC centroidal URDF");
  }
  const auto& full = kin.full_joint_names();
  const auto& active = kin.active_indices();
  const auto [x, y, yaw] = base_indices_;
  const auto valid_column = [&](Index col, const char* name) {
    return col >= 0 && col < static_cast<Index>(active.size()) && full[active[col]] == name;
  };
  if((x != -1 || y != -1 || yaw != -1) &&
     (!valid_column(x, "Mock_Base_X") || !valid_column(y, "Mock_Base_Y") || !valid_column(yaw, "Mock_Base_Yaw")))
  {
    throw std::invalid_argument("Invalid WBC centroidal base columns");
  }
  bodies_.reserve(robot.links_.size());
  state_.matrix.setZero(6, active.size());
  auto visit = [&](auto&& self, const urdf::LinkConstSharedPtr& link, Index parent) -> void {
    const Index index = bodies_.size();
    auto& b = bodies_.emplace_back();
    b.parent = parent;
    if(link->name == "Link_Base")
    {
      base_ = index;
    }
    if(const auto& inertial = link->inertial)
    {
      b.mass = inertial->mass;
      b.local_com = vector(inertial->origin.position);
      const Mat R = rotation(inertial->origin.rotation);
      Mat inertia;
      inertia << inertial->ixx, inertial->ixy, inertial->ixz, inertial->ixy, inertial->iyy, inertial->iyz,
          inertial->ixz, inertial->iyz, inertial->izz;
      b.inertia = R * inertia * R.transpose();
      if(!std::isfinite(b.mass) || b.mass < 0. || !b.local_com.allFinite() || !b.inertia.allFinite() ||
         (b.mass > 0. && b.inertia.llt().info() != Eigen::Success))
      {
        throw std::invalid_argument("Invalid WBC link inertia: " + link->name);
      }
      state_.mass += b.mass;
    }
    if(const auto& joint = link->parent_joint)
    {
      const auto& pose = joint->parent_to_joint_origin_transform;
      b.origin = vector(pose.position);
      b.joint_rotation = rotation(pose.rotation);
      if(joint->type != urdf::Joint::FIXED)
      {
        b.revolute = joint->type == urdf::Joint::REVOLUTE || joint->type == urdf::Joint::CONTINUOUS;
        b.axis = vector(joint->axis).normalized();
        const auto& mimic = joint->mimic;
        const auto it = std::find(full.begin(), full.end(), mimic ? mimic->joint_name : joint->name);
        if(it == full.end() || (!b.revolute && joint->type != urdf::Joint::PRISMATIC) || !b.axis.allFinite() ||
           b.axis.isZero())
        {
          throw std::invalid_argument("Invalid WBC centroidal coordinate: " + joint->name);
        }
        if(mimic)
        {
          b.scale = mimic->multiplier;
          b.offset = mimic->offset;
        }
        b.input = it - full.begin();
        const auto column = std::find(active.begin(), active.end(), b.input);
        if(column != active.end())
        {
          b.column = column - active.begin();
        }
      }
    }
    for(const auto& child : link->child_links)
    {
      self(self, child, index);
    }
  };
  visit(visit, robot.getRoot(), -1);
  if(base_ < 0 || !std::isfinite(state_.mass) || state_.mass <= 0.)
  {
    throw std::invalid_argument("WBC centroidal dynamics requires Link_Base and positive robot mass");
  }
}

void CentroidalDynamics::evaluate(const Eigen::VectorXd& q, const Eigen::VectorXd& dq)
{
  if(q.size() != full_size_ || dq.size() != full_size_ || !q.allFinite() || !dq.allFinite())
  {
    throw std::invalid_argument("Invalid WBC centroidal joint state");
  }
  auto& s = state_;
  s.com.setZero();
  for(auto& b : bodies_)
  {
    if(b.parent >= 0)
    {
      const auto& parent = bodies_[b.parent];
      const double position = b.input < 0 ? 0. : b.scale * q[b.input] + b.offset;
      const double speed = b.input < 0 ? 0. : b.scale * dq[b.input];
      b.R = parent.R * b.joint_rotation;
      b.direction = b.R * b.axis;
      Vec r = parent.R * b.origin;
      if(b.revolute)
      {
        b.R *= Eigen::AngleAxisd(position, b.axis).toRotationMatrix();
      }
      else
      {
        r += b.direction * position;
      }
      b.p = parent.p + r;
      b.omega = parent.omega;
      b.alpha = parent.alpha;
      b.v = parent.v + parent.omega.cross(r);
      b.a = parent.a + parent.alpha.cross(r) + parent.omega.cross(parent.omega.cross(r));
      const Vec relative = b.direction * speed;
      if(b.revolute)
      {
        b.omega += relative;
        b.alpha += parent.omega.cross(relative);
      }
      else
      {
        b.v += relative;
        b.a += 2. * parent.omega.cross(relative);
      }
    }
    b.com = b.p + b.R * b.local_com;
    s.com += b.mass * b.com;
  }
  s.com /= s.mass;
  const auto& base = bodies_[base_];
  s.root_T_base = Eigen::Isometry3d::Identity();
  s.root_T_base.linear() = base.R;
  s.root_T_base.translation() = base.p;
  s.momentum.setZero();
  s.bias.setZero();
  s.matrix.setZero();
  for(const auto& b : bodies_)
  {
    if(b.mass == 0.)
    {
      continue;
    }
    const Vec r = b.com - b.p, arm = b.com - s.com;
    const Mat I = b.R * b.inertia * b.R.transpose();
    const Vec linear = b.mass * (b.v + b.omega.cross(r));
    const Vec force = b.mass * (b.a + b.alpha.cross(r) + b.omega.cross(b.omega.cross(r)));
    s.momentum.head<3>() += linear;
    s.momentum.tail<3>() += I * b.omega + arm.cross(linear);
    s.bias.head<3>() += force;
    s.bias.tail<3>() += I * b.alpha + b.omega.cross(I * b.omega) + arm.cross(force);

    // Contract each ancestor's geometric Jacobian directly with this body's spatial inertia.
    for(const Body* j = &b; j->parent >= 0; j = &bodies_[j->parent])
    {
      if(j->column < 0)
      {
        continue;
      }
      const Vec axis = j->scale * j->direction;
      const Vec p = b.mass * (j->revolute ? axis.cross(b.com - j->p) : axis);
      auto column = s.matrix.col(j->column);
      column.head<3>() += p;
      column.tail<3>() += arm.cross(p);
      if(j->revolute)
      {
        column.tail<3>() += I * axis;
      }
    }
  }
  const auto [x, y, yaw] = base_indices_;
  if(yaw >= 0)
  {
    // d(R v_body)/dt also includes yaw_rate x v_root at constant body velocity.
    const std::array<Index, 2> xy{ x, y };
    auto columns = s.matrix(Eigen::all, xy);
    s.bias += columns * Vec::UnitZ().cross(base.v).head<2>() * base.omega.z();
    columns = (columns * base.R.topLeftCorner<2, 2>()).eval();
  }
  if(!s.com.allFinite() || !s.momentum.allFinite() || !s.matrix.allFinite() || !s.bias.allFinite())
  {
    throw std::runtime_error("Non-finite WBC centroidal dynamics");
  }
}
}  // namespace robot_solver_interface
