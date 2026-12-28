// SPDX-License-Identifier: Apache-2.0
#include "curobo_robot_runtime/kinematics_params.h"

#include <Eigen/Geometry>
#include <urdf_parser/urdf_parser.h>

#include <algorithm>
#include <cmath>
#include <limits>
#include <stdexcept>
#include <unordered_map>
#include <unordered_set>

namespace curobo::robot {
namespace {

using Index = std::int16_t;

Index checked_offset(std::size_t size) {
  if (size > static_cast<std::size_t>(std::numeric_limits<Index>::max())) {
    throw std::overflow_error("cuRobo topology exceeds the int16 offset range");
  }
  return static_cast<Index>(size);
}

float scalar(double value) {
  if (!std::isfinite(value) || std::abs(value) > std::numeric_limits<float>::max()) {
    throw std::invalid_argument("Invalid float32 URDF parameter");
  }
  return static_cast<float>(value);
}

std::array<float, 3> xyz(const urdf::Vector3& v) {
  return {scalar(v.x), scalar(v.y), scalar(v.z)};
}

Pose pose_of(const urdf::Pose& origin) {
  const auto& q = origin.rotation;
  return {xyz(origin.position), {scalar(q.w), scalar(q.x), scalar(q.y), scalar(q.z)}};
}

std::array<float, 12> transform_of(const urdf::Pose& origin) {
  const auto pose = pose_of(origin);
  std::array<float, 12> result;
  Eigen::Map<Eigen::Matrix<float, 3, 4, Eigen::RowMajor>> matrix(result.data());
  const auto& q = pose.quaternion;
  matrix.leftCols<3>() = Eigen::Quaternionf(q[0], q[1], q[2], q[3]).toRotationMatrix();
  matrix.col(3) = Eigen::Map<const Eigen::Vector3f>(pose.position.data());
  return result;
}

LinkCollision collision_of(Index index, const urdf::Collision& collision) {
  const auto pose = pose_of(collision.origin);
  const auto& name = collision.name;
  const auto& geometry = collision.geometry;
  if (!geometry) {
    throw std::invalid_argument("Missing collision geometry: " + name);
  }
  switch (geometry->type) {
    case urdf::Geometry::SPHERE:
      return {index, Sphere{name, pose, scalar(static_cast<const urdf::Sphere&>(*geometry).radius)}};
    case urdf::Geometry::BOX:
      return {index, Cuboid{name, pose, xyz(static_cast<const urdf::Box&>(*geometry).dim)}};
    case urdf::Geometry::CYLINDER: {
      const auto& cylinder = static_cast<const urdf::Cylinder&>(*geometry);
      return {index, Cylinder{name, pose, scalar(cylinder.radius), scalar(cylinder.length)}};
    }
    case urdf::Geometry::MESH: {
      const auto& mesh = static_cast<const urdf::Mesh&>(*geometry);
      return {index, MeshReference{name, pose, mesh.filename, xyz(mesh.scale)}};
    }
    default:
      throw std::invalid_argument("Unknown collision geometry: " + name);
  }
}

JointLimits limits_of(const urdf::Joint& joint) {
  constexpr auto inf = std::numeric_limits<float>::infinity();
  const bool continuous = joint.type == urdf::Joint::CONTINUOUS;
  const auto& limits = joint.limits;
  if (!limits) {
    if (continuous) return {-inf, inf, inf, inf};
    throw std::invalid_argument("Missing limits for " + joint.name);
  }
  if ((!continuous && limits->lower > limits->upper) || limits->velocity < 0 || limits->effort < 0) {
    throw std::invalid_argument("Invalid joint limits for " + joint.name);
  }
  return {continuous ? -inf : scalar(limits->lower), continuous ? inf : scalar(limits->upper),
          scalar(limits->velocity), scalar(limits->effort)};
}

// Collect all independent joints first so a mimic can reference a later branch.
void collect_links(const urdf::Link& link, Index parent, KinematicsParams& params,
                   std::vector<const urdf::Link*>& links,
                   std::unordered_map<std::string, Index>& drivers) {
  if (links.size() >= 500) {
    throw std::invalid_argument("cuRobo supports at most 500 links");
  }
  const auto index = static_cast<Index>(links.size());
  links.push_back(&link);
  params.link_names.push_back(link.name);
  params.link_map.push_back(parent);
  const auto& joint = link.parent_joint;
  if (joint && joint->type != urdf::Joint::FIXED && !joint->mimic) {
    drivers.emplace(joint->name, static_cast<Index>(params.num_dof()));
    params.joint_names.push_back(joint->name);
    params.joint_limits.push_back(limits_of(*joint));
  }
  for (const auto& child : link.child_links) {
    collect_links(*child, index, params, links, drivers);
  }
}

void add_joint(const urdf::ModelInterface& model, const urdf::Joint* joint,
               const std::unordered_map<std::string, Index>& drivers, KinematicsParams& params) {
  params.fixed_transforms.push_back(transform_of(joint ? joint->parent_to_joint_origin_transform
                                                       : urdf::Pose{}));
  if (!joint || joint->type == urdf::Joint::FIXED) {
    params.joint_map.push_back(-1);
    params.joint_map_type.push_back(-1);
    params.joint_offset_map.push_back({1, 0});
    return;
  }
  if (joint->type != urdf::Joint::REVOLUTE && joint->type != urdf::Joint::CONTINUOUS &&
      joint->type != urdf::Joint::PRISMATIC) {
    throw std::invalid_argument("Unsupported cuRobo joint: " + joint->name);
  }

  const Eigen::Vector3d axis(joint->axis.x, joint->axis.y, joint->axis.z);
  Eigen::Index component;
  axis.cwiseAbs().maxCoeff(&component);
  double scale = std::copysign(1.0, axis[component]);
  if (!axis.isApprox(scale * Eigen::Vector3d::Unit(component))) {
    throw std::invalid_argument("Expected an axis-aligned cuRobo joint: " + joint->name);
  }
  // Types 0..2 translate and 3..5 rotate about X/Y/Z. Fold the axis sign
  // into both coefficients of the composed mimic relation.
  params.joint_map_type.push_back((joint->type == urdf::Joint::PRISMATIC ? 0 : 3) + component);
  double offset = 0;
  const auto* source = joint;
  std::unordered_set<const urdf::Joint*> visited;
  while (source->mimic) {
    if (!visited.insert(source).second) {
      throw std::invalid_argument("Cyclic mimic joint: " + joint->name);
    }
    const auto& mimic = *source->mimic;
    offset += scale * mimic.offset;
    scale *= mimic.multiplier;
    source = model.getJoint(mimic.joint_name).get();
    if (!source || source->type == urdf::Joint::FIXED) {
      throw std::invalid_argument("Invalid mimic source for " + joint->name);
    }
  }
  params.joint_map.push_back(drivers.at(source->name));
  params.joint_offset_map.push_back({scalar(scale), scalar(offset)});
}

void build_topology(KinematicsParams& params) {
  const auto count = params.link_names.size();
  const auto words = (count + 31) / 32;
  params.joint_link_influence_words.resize(count * words);
  params.link_chain_offsets.push_back(0);
  std::vector<std::vector<Index>> joint_links(params.num_dof());
  for (Index link = 0; link < static_cast<Index>(count); ++link) {
    const auto start = params.link_chain_data.size();
    for (Index ancestor = link;; ancestor = params.link_map[ancestor]) {
      params.link_chain_data.push_back(ancestor);
      params.joint_link_influence_words[ancestor * words + link / 32] |=
          std::uint32_t{1} << (link % 32);
      if (ancestor == 0) break;
    }
    std::reverse(params.link_chain_data.begin() + start, params.link_chain_data.end());
    params.link_chain_offsets.push_back(checked_offset(params.link_chain_data.size()));
    const auto joint = params.joint_map[link];
    if (joint >= 0) joint_links[joint].push_back(link);
  }

  params.joint_links_offsets.push_back(0);
  for (const auto& row : joint_links) {
    params.joint_links_data.insert(params.joint_links_data.end(), row.begin(), row.end());
    params.joint_links_offsets.push_back(checked_offset(params.joint_links_data.size()));
  }
  params.tool_joint_links_offsets.push_back(0);
  for (const auto tool : params.tool_frame_map) {
    for (const auto& row : joint_links) {
      for (const auto link : row) {
        const auto mask = params.joint_link_influence_words[link * words + tool / 32];
        if (mask & (std::uint32_t{1} << (tool % 32))) {
          params.tool_joint_links_data.push_back(link);
        }
      }
      params.tool_joint_links_offsets.push_back(checked_offset(params.tool_joint_links_data.size()));
    }
  }
}
}  // namespace

KinematicsParams KinematicsParams::from_urdf(const urdf::ModelInterface& model,
                                            const std::vector<std::string>& tools) {
  if (!model.getRoot()) throw std::invalid_argument("Missing URDF root");
  KinematicsParams params;
  std::vector<const urdf::Link*> links;
  std::unordered_map<std::string, Index> drivers;
  collect_links(*model.getRoot(), 0, params, links, drivers);
  if (drivers.empty()) throw std::invalid_argument("cuRobo requires at least one independent joint");

  params.tool_frames = tools;
  for (std::size_t i = 0; i < links.size(); ++i) {
    const auto& link = *links[i];
    add_joint(model, link.parent_joint.get(), drivers, params);
    std::array<float, 4> mass_com{};
    if (link.inertial) {
      const auto com = xyz(link.inertial->origin.position);
      mass_com = {com[0], com[1], com[2], scalar(link.inertial->mass)};
    }
    params.link_masses_com.push_back(mass_com);
    for (const auto& collision : link.collision_array) {
      params.collision_geometry.push_back(collision_of(static_cast<Index>(i), *collision));
    }
    if (tools.empty() && link.child_links.empty()) params.tool_frames.push_back(link.name);
  }
  std::unordered_set<std::string> seen;
  for (const auto& name : params.tool_frames) {
    const auto it = std::find(params.link_names.begin(), params.link_names.end(), name);
    if (it == params.link_names.end() || !seen.insert(name).second) {
      throw std::invalid_argument("Unknown or duplicate cuRobo tool frame: " + name);
    }
    params.tool_frame_map.push_back(static_cast<Index>(it - params.link_names.begin()));
  }
  build_topology(params);
  return params;
}

KinematicsParams KinematicsParams::from_urdf_string(const std::string& xml,
                                                   const std::vector<std::string>& tools) {
  const auto model = urdf::parseURDF(xml);
  if (!model) throw std::invalid_argument("Invalid URDF XML");
  return from_urdf(*model, tools);
}
}  // namespace curobo::robot
