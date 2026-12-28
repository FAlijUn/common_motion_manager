#include <robot_kinematics_interface/curobo/kinematics.hpp>
#include <curobo_robot_runtime/differential_ik.h>
#include <robot_model_interface/curobo/robot_model.hpp>

#include <algorithm>
#include <cmath>
#include <limits>
#include <stdexcept>
#include <utility>

namespace robot_kinematics_interface
{
namespace
{
using curobo::robot::Kinematics;

void check(cudaError_t status)
{
  if(status != cudaSuccess)
  {
    throw std::runtime_error(std::string("cuRobo kinematics: ") + cudaGetErrorString(status));
  }
}

// Separate cudaMalloc allocations preserve the alignment required by the fused kernel.
struct Buffer
{
  std::vector<float> host;
  std::unique_ptr<float, decltype(&cudaFree)> device{nullptr, cudaFree};

  explicit Buffer(std::size_t size) : host(size)
  {
    void* ptr = nullptr;
    check(cudaMalloc(&ptr, size * sizeof(float)));
    device.reset(static_cast<float*>(ptr));
  }
  void download()
  {
    check(cudaMemcpy(host.data(), device.get(), host.size() * sizeof(float), cudaMemcpyDeviceToHost));
  }
};

std::vector<std::string> joint_names(const Kinematics& model)
{
  std::vector<std::string> names;
  for(int i = 0; i < model.info().num_dof; ++i)
  {
    names.push_back(model.joint_name(i));
  }
  return names;
}

std::vector<std::string> frame_names(const Kinematics& model)
{
  std::vector<std::string> names;
  for(int i = 0; i < model.info().num_tool_frames; ++i)
  {
    names.push_back(model.tool_frame_name(i));
  }
  return names;
}

class CuRoboKinematics final : public KinematicsInterface
{
public:
  CuRoboKinematics(const Kinematics& model, int device, const std::vector<std::string>& native_frames,
                   KinematicsSelection selection,
                   std::unique_ptr<robot_model_interface::CuRoboRobotModel> owner = {})
    : KinematicsInterface(joint_names(model), native_frames, std::move(selection)), owner_(std::move(owner)), model_(model), device_(device),
      input_(full_joint_names().size()), positions_(3 * native_frames.size()), quaternions_(4 * native_frames.size()),
      jacobians_(6 * native_frames.size() * full_joint_names().size())
  {
    for(const auto& frame : tool_frames())
    {
      const auto it = std::find(native_frames.begin(), native_frames.end(), frame);
      if(it == native_frames.end())
      {
        throw std::invalid_argument("TCP not bound in cuRobo model: " + frame);
      }
      frame_indices_.push_back(it - native_frames.begin());
    }
  }

  std::unique_ptr<curobo::robot::DifferentialIk> make_differential_ik(const curobo::robot::DifferentialIkConfig& config) const
  {
    return std::make_unique<curobo::robot::DifferentialIk>(model_,
        std::vector<int>(active_indices().begin(), active_indices().end()),
        std::vector<int>(frame_indices_.begin(), frame_indices_.end()), device_, config);
  }

private:
  void compute(Eigen::Ref<const Eigen::VectorXd> q, std::span<FrameKinematics> out) override
  {
    check(cudaSetDevice(device_));
    for(Eigen::Index i = 0; i < q.size(); ++i)
    {
      if(std::abs(q[i]) > std::numeric_limits<float>::max())
      {
        throw std::invalid_argument("Joint position exceeds float range");
      }
      input_.host[i] = static_cast<float>(q[i]);
    }
    check(cudaMemcpy(input_.device.get(), input_.host.data(), input_.host.size() * sizeof(float), cudaMemcpyHostToDevice));
    model_.forward(input_.device.get(), positions_.device.get(), quaternions_.device.get(), jacobians_.device.get(), 1, 1);
    positions_.download();
    quaternions_.download();
    jacobians_.download();
    using NativeJacobian = Eigen::Matrix<float, 6, Eigen::Dynamic, Eigen::RowMajor>;
    for(std::size_t i = 0; i < out.size(); ++i)
    {
      const auto frame = frame_indices_[i];
      const auto* quat = quaternions_.host.data() + frame * 4;
      out[i].root_T_tcp.setIdentity();
      out[i].root_T_tcp.linear() = Eigen::Quaterniond(quat[0], quat[1], quat[2], quat[3]).normalized().toRotationMatrix();
      out[i].root_T_tcp.translation() = Eigen::Map<const Eigen::Vector3f>(positions_.host.data() + 3 * frame).cast<double>();
      Eigen::Map<const NativeJacobian> jac(jacobians_.host.data() + frame * 6 * q.size(), 6, q.size());
      for(std::size_t col = 0; col < active_indices().size(); ++col)
      {
        out[i].jacobian.col(col) = jac.col(active_indices()[col]).cast<double>();
      }
    }
  }

  std::unique_ptr<robot_model_interface::CuRoboRobotModel> owner_;
  const Kinematics& model_;
  int device_;
  Buffer input_, positions_, quaternions_, jacobians_;
  std::vector<std::size_t> frame_indices_;
};
}  // namespace

std::unique_ptr<curobo::robot::DifferentialIk> make_curobo_differential_ik(const KinematicsInterface& evaluator)
{
  return make_curobo_differential_ik(evaluator, {});
}

std::unique_ptr<curobo::robot::DifferentialIk> make_curobo_differential_ik(
    const KinematicsInterface& evaluator, const curobo::robot::DifferentialIkConfig& config)
{
  const auto* curobo_model = dynamic_cast<const CuRoboKinematics*>(&evaluator);
  if(!curobo_model)
  {
    throw std::invalid_argument("Differential LM requires cuRobo kinematics");
  }
  return curobo_model->make_differential_ik(config);
}

std::unique_ptr<KinematicsInterface> make_curobo_kinematics(
    const robot_model_interface::CuRoboRobotModel& robot, KinematicsSelection selection)
{
  const auto& model = robot.native_model();
  check(cudaSetDevice(robot.device_ordinal()));
  return std::make_unique<CuRoboKinematics>(model, robot.device_ordinal(), frame_names(model), std::move(selection));
}
std::unique_ptr<KinematicsInterface> make_curobo_kinematics(
    const robot_model_interface::RobotDescription& description, int device, KinematicsSelection selection)
{
  auto robot = std::make_unique<robot_model_interface::CuRoboRobotModel>(selection.tool_frames, device);
  robot->load(description);
  const auto& native = robot->native_model();
  check(cudaSetDevice(device));
  return std::make_unique<CuRoboKinematics>(native, device, frame_names(native), std::move(selection), std::move(robot));
}
}  // namespace robot_kinematics_interface
