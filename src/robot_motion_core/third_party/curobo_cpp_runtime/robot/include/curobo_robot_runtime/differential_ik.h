// SPDX-License-Identifier: Apache-2.0
#pragma once

#include <memory>
#include <vector>

namespace curobo::robot {
class Kinematics;

struct DifferentialIkConfig {
  int iterations{8};
  float optimization_dt{0.1F};
  float position_weight{10000.F};
  float orientation_weight{1000.F};
  float velocity_weight{1.F};
  float acceleration_weight{1.F};
};

// Single-seed LM-only mode for an in-memory FK model. One instance per servo loop.
// The model must outlive the solver. Joint and tool indices refer to the native FK model.
class DifferentialIk final {
 public:
  DifferentialIk(const Kinematics& model, const std::vector<int>& joints,
                 const std::vector<int>& tools, int device, DifferentialIkConfig config = {});
  ~DifferentialIk();

  struct Goal {
    float position[3];
    float wxyz[4];
    int enabled;
  };
  // All inputs are host values. q is in full model order, the other joint vectors
  // are in active order. The local solution may make partial progress in one tick.
  std::vector<float> solve(const std::vector<float>& q, const std::vector<float>& velocity,
                           const std::vector<float>& lower, const std::vector<float>& upper,
                           const std::vector<Goal>& goals);

 private:
  struct Impl;
  std::unique_ptr<Impl> impl_;
};
}  // namespace curobo::robot
