// SPDX-License-Identifier: Apache-2.0
#pragma once

#include <array>
#include <cstdint>
#include <string>
#include <variant>
#include <vector>

#include "curobo_robot_runtime/scene.h"

namespace urdf {
class ModelInterface;
}

namespace curobo::robot {

struct JointLimits {
  float lower;
  float upper;
  float velocity;
  float effort;
};

// Retain the resource URI and scale until a collision backend loads the mesh.
struct MeshReference {
  std::string name;
  Pose pose;
  std::string filename;
  std::array<float, 3> scale;
};

struct LinkCollision {
  std::int16_t link_index;
  std::variant<Sphere, Cuboid, Cylinder, MeshReference> geometry;
};

/** Owning, host-side robot parameters. Construction requires no CUDA context. */
struct KinematicsParams {
  // An empty tool selection uses all leaf links. Explicit frames retain caller order.
  static KinematicsParams from_urdf(const urdf::ModelInterface& model,
                                    const std::vector<std::string>& tool_frames = {});
  static KinematicsParams from_urdf_string(const std::string& xml,
                                           const std::vector<std::string>& tool_frames = {});

  std::size_t num_dof() const noexcept { return joint_names.size(); }

  // Parent-before-child order. Fixed links use -1 for joint index and type.
  std::vector<std::string> link_names;
  std::vector<std::int16_t> link_map;
  std::vector<std::int16_t> joint_map;
  std::vector<std::int8_t> joint_map_type;
  std::vector<std::array<float, 12>> fixed_transforms;  // Row-major 3x4.
  std::vector<std::array<float, 2>> joint_offset_map;   // Scale, offset.
  std::vector<std::array<float, 4>> link_masses_com;    // Local x,y,z, mass.
  std::vector<LinkCollision> collision_geometry;

  // Independent joints only. Mimics share their driver's index.
  std::vector<std::string> joint_names;
  std::vector<JointLimits> joint_limits;
  std::vector<std::string> tool_frames;
  std::vector<std::int16_t> tool_frame_map;

  // CSR rows are indexed by link, independent joint, and tool * num_dof() + joint.
  std::vector<std::int16_t> link_chain_data, link_chain_offsets;
  std::vector<std::int16_t> joint_links_data, joint_links_offsets;
  std::vector<std::int16_t> tool_joint_links_data, tool_joint_links_offsets;
  // One row per link, one bit per descendant (including itself).
  std::vector<std::uint32_t> joint_link_influence_words;
};

}  // namespace curobo::robot
