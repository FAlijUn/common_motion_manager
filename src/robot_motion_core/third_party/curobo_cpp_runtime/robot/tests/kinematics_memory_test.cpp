// SPDX-License-Identifier: Apache-2.0
#include "curobo_robot_runtime/kinematics.h"
#include "cuda_check.h"
#include "robot_runtime.h"

#include <algorithm>
#include <cmath>
#include <filesystem>
#include <fstream>
#include <iostream>
#include <iterator>
#include <memory>
#include <stdexcept>

namespace {
using curobo::robot::Kinematics;
using curobo::robot::KinematicsArtifact;

template <class Action>
void expect_failure(Action action, const std::string& message) {
  try {
    action();
  } catch (const std::runtime_error& error) {
    if (std::string(error.what()).find(message) != std::string::npos) return;
    throw;
  }
  throw std::runtime_error("expected failure: " + message);
}

KinematicsArtifact read_fixture(const std::filesystem::path& directory) {
  std::ifstream json(directory / "robot_kinematics_manifest.json");
  if (!json) throw std::runtime_error("cannot open test manifest");
  KinematicsArtifact artifact;
  artifact.manifest_json.assign(std::istreambuf_iterator<char>(json), {});
  const auto m = curobo_robot_runtime::load_manifest(directory.string());
  const auto read = [&](const std::string& key) {
    if (key.empty()) return;
    std::ifstream file(directory / key, std::ios::binary);
    if (!file) throw std::runtime_error("cannot open test blob: " + key);
    artifact.blobs[key].assign(std::istreambuf_iterator<char>(file), {});
  };
  for (const auto* tensor : {&m.fixed_transforms, &m.joint_map_type, &m.joint_map,
                             &m.link_map, &m.tool_frame_map, &m.joint_offset_map,
                             &m.tool_joint_links_data, &m.tool_joint_links_offsets,
                             &m.joint_link_influence_words, &m.joint_links_data,
                             &m.joint_links_offsets, &m.link_masses_com}) {
    read(tensor->file);
  }
  read(m.kernel.cubin);
  return artifact;
}

std::vector<float> evaluate(const Kinematics& model) {
  const auto info = model.info();
  const size_t dof = info.num_dof;
  const size_t tools = info.num_tool_frames;
  const size_t output_size = tools * (7 + 6 * dof);
  void* allocation = nullptr;
  CRR_CUDA_CHECK(cudaMalloc(&allocation, (dof + output_size) * sizeof(float)));
  std::unique_ptr<float, decltype(&cudaFree)> storage(static_cast<float*>(allocation), cudaFree);
  auto* data = storage.get();
  const std::vector<float> q(dof, 0.25f);
  CRR_CUDA_CHECK(cudaMemcpy(data, q.data(), dof * sizeof(float), cudaMemcpyHostToDevice));
  auto* xyz = data + dof;
  auto* quat = xyz + tools * 3;
  auto* jac = quat + tools * 4;
  model.forward(data, xyz, quat, jac, 1, 1);
  std::vector<float> result(output_size);
  CRR_CUDA_CHECK(cudaMemcpy(result.data(), xyz, output_size * sizeof(float), cudaMemcpyDeviceToHost));
  return result;
}

void check_fixture(const std::filesystem::path& directory) {
  const Kinematics disk(directory.string());
  auto artifact = read_fixture(directory);
  const auto manifest = curobo_robot_runtime::load_manifest(directory.string());
  const Kinematics memory(artifact);

  artifact.blobs.erase(manifest.kernel.cubin);
  expect_failure([&] { Kinematics invalid(artifact); }, manifest.kernel.cubin);
  artifact.blobs.at(manifest.fixed_transforms.file).pop_back();
  expect_failure([&] { Kinematics invalid(artifact); }, "fixed_transforms");
  artifact = {};  // Runtime must own everything it needs after construction.

  const auto info = disk.info();
  const auto loaded = memory.info();
  if (loaded.num_links != info.num_links || loaded.num_dof != info.num_dof ||
      loaded.num_tool_frames != info.num_tool_frames) {
    throw std::runtime_error("dimension mismatch");
  }
  for (int i = 0; i < info.num_dof; ++i) {
    if (memory.joint_name(i) != disk.joint_name(i)) throw std::runtime_error("joint name mismatch");
  }
  for (int i = 0; i < info.num_tool_frames; ++i) {
    if (memory.tool_frame_name(i) != disk.tool_frame_name(i)) throw std::runtime_error("tool name mismatch");
  }
  const auto actual = evaluate(memory);
  if (actual != evaluate(disk) ||
      !std::ranges::all_of(actual, [](float x) { return std::isfinite(x); })) {
    throw std::runtime_error("FK/Jacobian mismatch or non-finite result");
  }
  std::cout << "FK and Jacobians match. First tool xyz: "
            << actual[0] << ' ' << actual[1] << ' ' << actual[2] << '\n';
}
}  // namespace

int main(int argc, char** argv) {
  try {
    if (argc == 1) {
      expect_failure([] { Kinematics invalid(KinematicsArtifact{}); }, "manifest");
      return 0;
    }
    if (argc != 2) return 1;
    if (!argv[1][0]) return 77;
    check_fixture(argv[1]);
  } catch (const std::exception& error) {
    std::cerr << error.what() << '\n';
    return 1;
  }
  return 0;
}
