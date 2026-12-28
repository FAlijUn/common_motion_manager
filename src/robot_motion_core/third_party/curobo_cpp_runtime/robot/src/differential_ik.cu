// SPDX-License-Identifier: Apache-2.0
#include "curobo_robot_runtime/differential_ik.h"
#include "curobo_robot_runtime/kinematics.h"
#include "cuda_check.h"
#include "robot_runtime.h"
#include "warp_abi.h"

#include <algorithm>
#include <cmath>
#include <set>
#include <stdexcept>

namespace curobo::robot {
namespace {
using namespace detail;
using curobo_robot_runtime::DeviceBuffer;
using curobo_robot_runtime::KernelModule;
namespace compiled {
#include "differential_lm_images.hpp"
}
using compiled::capacity;
using compiled::max_tools;
constexpr int pose_rows = 6 * max_tools, rows = pose_rows + capacity;

struct Selection {
  int joints[capacity], tools[max_tools], n, num_tools, full;
};
struct Input {
  float velocity[capacity], lower[capacity], upper[capacity];
  DifferentialIk::Goal goals[max_tools];
};
struct Linearization {
  float jacobian[rows][capacity], gradient[capacity], cost;
};
struct State {
  Linearization current, trial;
  float q[capacity], trial_q[capacity], damping, predicted;
};

__global__ void seed(const float* measured, const Input* in, Selection sel, State* state) {
  int j = threadIdx.x;
  if (j < capacity)
    state->q[j] = j < sel.n ? fminf(in->upper[j], fmaxf(in->lower[j], measured[sel.joints[j]])) : 0.F;
  if (j == 0) state->damping = 1.F;
}

__global__ void scatter(const float* active, Selection sel, float* full) {
  int j = threadIdx.x;
  if (j < sel.n) full[sel.joints[j]] = active[j];
}

// Log of current * inverse(goal), in model-root axes, with shortest-arc quaternion sign.
__device__ void orientation_error(const float* a, const float* b, float* out) {
  float w = a[0]*b[0] + a[1]*b[1] + a[2]*b[2] + a[3]*b[3];
  float x = -a[0]*b[1] + a[1]*b[0] - a[2]*b[3] + a[3]*b[2];
  float y = -a[0]*b[2] + a[1]*b[3] + a[2]*b[0] - a[3]*b[1];
  float z = -a[0]*b[3] - a[1]*b[2] + a[2]*b[1] + a[3]*b[0];
  float norm = sqrtf(x*x + y*y + z*z);
  float scale = copysignf(norm > 1.e-7F ? 2.F * atan2f(norm, fabsf(w)) / norm : 2.F, w);
  out[0] = scale*x; out[1] = scale*y; out[2] = scale*z;
}

__global__ void linearize(const float* measured, const Input* in, Selection sel, const float* q,
                          const float* xyz, const float* quat, const float* jac,
                          DifferentialIkConfig cfg, Linearization* out) {
  const float dt = cfg.optimization_dt;
  __shared__ float residual[pose_rows], motion_cost[capacity];
  int j = threadIdx.x;
  if (j < max_tools) {
    auto* e = residual + 6*j;
    for (int row = 0; row < 6; ++row) e[row] = 0.F;
    if (j < sel.num_tools && in->goals[j].enabled) {
      int tool = sel.tools[j];
      for (int axis = 0; axis < 3; ++axis) e[axis] = xyz[3*tool+axis] - in->goals[j].position[axis];
      orientation_error(quat + 4*tool, in->goals[j].wxyz, e + 3);
    }
  }
  __syncthreads();
  if (j < capacity) {
    bool free = j < sel.n && in->lower[j] != in->upper[j];
    float g = 0.F;
    for (int row = 0; row < pose_rows; ++row) {
      int target = row / 6, axis = row % 6;
      float weight = axis < 3 ? cfg.position_weight : cfg.orientation_weight;
      float value = 0.F;
      if (free && target < sel.num_tools && in->goals[target].enabled)
        value = jac[(sel.tools[target]*6 + axis)*sel.full + sel.joints[j]];
      out->jacobian[row][j] = sqrtf(weight) * value;
      g += weight * value * residual[row];
    }
    // Combine the two diagonal Hessians; keep both residuals in the true cost and gradient.
    float v = free ? (q[j] - measured[sel.joints[j]]) / dt : 0.F;
    float dv = free ? v - in->velocity[j] : 0.F;
    for (int k = 0; k < capacity; ++k)
      out->jacobian[pose_rows+k][j] = (free && k == j) ? sqrtf(cfg.velocity_weight/dt + cfg.acceleration_weight/(dt*dt)) : 0.F;
    out->gradient[j] = g + cfg.velocity_weight * v + cfg.acceleration_weight * dv / dt;
    motion_cost[j] = cfg.velocity_weight*dt*v*v + cfg.acceleration_weight*dv*dv;
  }
  __syncthreads();
  if (j == 0) {
    float sum = 0.F;
    for (int i = 0; i < capacity; ++i) sum += motion_cost[i];
    for (int r = 0; r < pose_rows; ++r)
      sum += (r % 6 < 3 ? cfg.position_weight : cfg.orientation_weight) * residual[r]*residual[r];
    out->cost = 0.5F * sum;
  }
}

__global__ void project(const Input* in, Selection sel, State* state) {
  __shared__ float delta[capacity];
  int j = threadIdx.x;
  bool clipped = false;
  if (j < capacity) {
    float value = state->trial_q[j];
    float feasible = j < sel.n ? fminf(in->upper[j], fmaxf(in->lower[j], value)) : 0.F;
    // Keep numerical failures visible to the trust-ratio check.
    if (!isfinite(value)) feasible = value;
    clipped = value != feasible;
    state->trial_q[j] = feasible;
    delta[j] = feasible - state->q[j];
  }
  int any_clipped = __syncthreads_or(clipped);
  if (j == 0 && any_clipped) {
    // The unconstrained kernel's predicted reduction no longer describes a projected step.
    float reduction = 0.F;
    for (int k = 0; k < capacity; ++k) reduction -= state->current.gradient[k] * delta[k];
    for (int r = 0; r < rows; ++r) {
      float jd = 0.F;
      for (int k = 0; k < capacity; ++k) jd += state->current.jacobian[r][k] * delta[k];
      reduction -= 0.5F * jd*jd;
    }
    state->predicted = reduction;
  }
}

struct Stage {
  KernelModule module;
  int shared{};
  void load(compiled::Image image) {
    module.load(std::vector<uint8_t>(image.data, image.data + image.size), image.symbol);
    shared = image.shared;
    if (shared) module.set_max_dynamic_shared_memory(shared);
  }
  void launch(cudaStream_t stream, const std::vector<void*>& args) const {
    module.launch(1, 32, shared, reinterpret_cast<CUstream>(stream), args);
  }
};

template <class T> T* allocate(DeviceBuffer& buffer, size_t count) {
  buffer.allocate(sizeof(T) * count);
  return reinterpret_cast<T*>(buffer.ptr());
}
}  // namespace

struct DifferentialIk::Impl {
  const Kinematics& model;
  Selection sel{};
  DifferentialIkConfig config;
  int device;
  Stage lm, update, finish;
  DeviceBuffer buffers[7];
  float *measured, *full, *xyz, *quat, *jac;
  Input* input;
  State* state;
  cudaStream_t stream{};
  cudaGraphExec_t graph{};

  Impl(const Kinematics& k, const std::vector<int>& joints, const std::vector<int>& tools, int ordinal,
       DifferentialIkConfig settings)
      : model(k), config(settings), device(ordinal) {
    if (config.iterations < 1 || !std::isfinite(config.optimization_dt) || config.optimization_dt <= 0.F)
      throw std::invalid_argument("Invalid cuRobo LM iterations or optimization_dt");
    for (float w : {config.position_weight, config.orientation_weight, config.velocity_weight, config.acceleration_weight})
      if (!std::isfinite(w) || w < 0.F) throw std::invalid_argument("Invalid cuRobo LM weight");
    if (config.position_weight == 0.F && config.orientation_weight == 0.F)
      throw std::invalid_argument("cuRobo LM requires a positive tracking weight");
    auto info = model.info();
    auto valid = [](const auto& v, int count, size_t limit) {
      return !v.empty() && v.size() <= limit && std::set<int>(v.begin(), v.end()).size() == v.size() &&
             std::all_of(v.begin(), v.end(), [count](int i) { return i >= 0 && i < count; });
    };
    if (!valid(joints, info.num_dof, capacity) || !valid(tools, info.num_tool_frames, max_tools))
      throw std::invalid_argument("Invalid differential IK joint/tool selection");
    sel.full = info.num_dof; sel.n = joints.size(); sel.num_tools = tools.size();
    std::copy(joints.begin(), joints.end(), sel.joints);
    std::copy(tools.begin(), tools.end(), sel.tools);
    CRR_CUDA_CHECK(cudaSetDevice(device));
    cudaDeviceProp prop{};
    CRR_CUDA_CHECK(cudaGetDeviceProperties(&prop, device));
    auto images = compiled::kernels(10*prop.major + prop.minor);
    lm.load(images.lm); update.load(images.update); finish.load(images.finish);
    measured = allocate<float>(buffers[0], sel.full);
    full = allocate<float>(buffers[1], sel.full);
    xyz = allocate<float>(buffers[2], 3 * info.num_tool_frames);
    quat = allocate<float>(buffers[3], 4 * info.num_tool_frames);
    jac = allocate<float>(buffers[4], 6 * info.num_tool_frames * sel.full);
    input = allocate<Input>(buffers[5], 1);
    state = allocate<State>(buffers[6], 1);
    CRR_CUDA_CHECK(cudaStreamCreateWithFlags(&stream, cudaStreamNonBlocking));
    cudaGraph_t captured{};
    try {
      CRR_CUDA_CHECK(cudaStreamBeginCapture(stream, cudaStreamCaptureModeThreadLocal));
      record();
      CRR_CUDA_CHECK(cudaStreamEndCapture(stream, &captured));
      CRR_CUDA_CHECK(cudaGraphInstantiate(&graph, captured, 0));
    } catch (...) {
      if (!captured) cudaStreamEndCapture(stream, &captured);
      if (captured) cudaGraphDestroy(captured);
      cudaStreamDestroy(stream);
      throw;
    }
    cudaGraphDestroy(captured);
  }
  ~Impl() {
    cudaSetDevice(device);
    cudaGraphExecDestroy(graph);
    cudaStreamDestroy(stream);
  }

  void evaluate(float* q, Linearization* objective) {
    scatter<<<1, 32, 0, stream>>>(q, sel, full);
    model.forward(full, xyz, quat, jac, 1, 1, stream);
    linearize<<<1, 32, 0, stream>>>(measured, input, sel, q, xyz, quat, jac, config, objective);
    CRR_CUDA_CHECK(cudaGetLastError());
  }
  void record() {
    CRR_CUDA_CHECK(cudaMemcpyAsync(full, measured, sizeof(float)*sel.full, cudaMemcpyDeviceToDevice, stream));
    seed<<<1, 32, 0, stream>>>(measured, input, sel, state);
    evaluate(state->q, &state->current);
    auto scalar = [](float* p) { return warp_array_1d(reinterpret_cast<uint64_t>(p), 1, sizeof(float)); };
    auto vector = [](float* p) { return warp_array_2d(reinterpret_cast<uint64_t>(p), 1, capacity, sizeof(float)); };
    auto matrix = [](float* p) { return warp_array_3d(reinterpret_cast<uint64_t>(p), 1, rows, capacity, sizeof(float)); };
    auto current = vector(state->q), trial = vector(state->trial_q);
    auto g = vector(state->current.gradient), trial_g = vector(state->trial.gradient);
    auto j = matrix(state->current.jacobian[0]), trial_j = matrix(state->trial.jacobian[0]);
    auto cost = scalar(&state->current.cost), trial_cost = scalar(&state->trial.cost);
    auto damping = scalar(&state->damping), predicted = scalar(&state->predicted);
    auto batch = warp_tiled_bounds_1d(1, 32);
    auto coords = warp_tiled_bounds_2d(1, capacity);
    auto one = warp_bounds_1d(1);
    float rho_min = 1.e-5F, factor = 2.F, damping_min = 1.e-5F, damping_max = 1.e10F;
    for (int i = 0; i < config.iterations; ++i) {
      lm.launch(stream, {&batch, &j, &g, &damping, &current, &trial, &predicted});
      project<<<1, 32, 0, stream>>>(input, sel, state);
      evaluate(state->trial_q, &state->trial);
      update.launch(stream, {&coords, &current, &trial, &j, &trial_j, &g, &trial_g, &cost, &trial_cost,
                             &predicted, &damping, &rho_min, &factor, &damping_min, &damping_max});
      finish.launch(stream, {&one, &cost, &trial_cost, &predicted, &rho_min});
    }
  }
};

DifferentialIk::DifferentialIk(const Kinematics& model, const std::vector<int>& joints,
                               const std::vector<int>& tools, int device, DifferentialIkConfig config)
    : impl_(std::make_unique<Impl>(model, joints, tools, device, config)) {}
DifferentialIk::~DifferentialIk() = default;

std::vector<float> DifferentialIk::solve(const std::vector<float>& q, const std::vector<float>& velocity,
                                         const std::vector<float>& lower, const std::vector<float>& upper,
                                         const std::vector<Goal>& goals) {
  auto& s = *impl_;
  auto finite = [](const auto& v) { return std::all_of(v.begin(), v.end(), [](float x) { return std::isfinite(x); }); };
  size_t n = s.sel.n;
  if (q.size() != size_t(s.sel.full) || velocity.size() != n || lower.size() != n || upper.size() != n ||
      goals.size() != size_t(s.sel.num_tools) || !finite(q) || !finite(velocity) || !finite(lower) || !finite(upper))
    throw std::invalid_argument("Invalid differential IK input");
  Input host{};
  for (size_t i = 0; i < n; ++i) {
    if (lower[i] > upper[i]) throw std::invalid_argument("Empty differential IK interval");
    host.lower[i] = lower[i]; host.upper[i] = upper[i]; host.velocity[i] = velocity[i];
  }
  for (size_t i = 0; i < goals.size(); ++i) {
    const auto& goal = goals[i];
    if (goal.enabled) {
      float norm = 0.F;
      for (float v : goal.wxyz) norm += v*v;
      if (!std::isfinite(norm) || std::abs(norm-1.F) > 1.e-4F ||
          !std::all_of(goal.position, goal.position + 3, [](float x){ return std::isfinite(x); }))
        throw std::invalid_argument("Invalid differential IK target pose");
    }
    host.goals[i] = goal;
  }
  std::vector<float> result(n);
  float cost;
  CRR_CUDA_CHECK(cudaSetDevice(s.device));
  CRR_CUDA_CHECK(cudaMemcpyAsync(s.measured, q.data(), q.size()*sizeof(float), cudaMemcpyHostToDevice, s.stream));
  CRR_CUDA_CHECK(cudaMemcpyAsync(s.input, &host, sizeof(host), cudaMemcpyHostToDevice, s.stream));
  CRR_CUDA_CHECK(cudaGraphLaunch(s.graph, s.stream));
  CRR_CUDA_CHECK(cudaMemcpyAsync(result.data(), s.state->q, n*sizeof(float), cudaMemcpyDeviceToHost, s.stream));
  CRR_CUDA_CHECK(cudaMemcpyAsync(&cost, &s.state->current.cost, sizeof(float), cudaMemcpyDeviceToHost, s.stream));
  CRR_CUDA_CHECK(cudaStreamSynchronize(s.stream));
  if (!std::isfinite(cost) || !finite(result)) throw std::runtime_error("Non-finite differential IK result");
  for (size_t i = 0; i < n; ++i)
    if (result[i] < lower[i] || result[i] > upper[i]) throw std::runtime_error("Differential IK target outside bounds");
  return result;
}
}  // namespace curobo::robot
