#pragma once

#include <rclcpp/executors/single_threaded_executor.hpp>
#include <rclcpp/node.hpp>

#include <atomic>
#include <thread>

namespace robot_motion_hardware
{
class VirtualSupport;

// One instance per simulation run. Only the physics thread calls apply_pending() and touches the support.
class MujocoSimulationInterface
{
public:
  MujocoSimulationInterface();
  ~MujocoSimulationInterface();

  void apply_pending(VirtualSupport& support, bool& paused) noexcept;
  // Call after the last physics step to unblock a service waiting for acknowledgement.
  void close() noexcept;

private:
  enum class Operation
  {
    kIdle,
    kEnable,
    kMove,
    kRelease,
    kResume,
    kStopped
  };

  bool submit(Operation operation, double height = 0.0);
  void run(std::stop_token token);

  // The single-threaded executor submits one operation at a time. The atomic handoff
  // transfers ownership of the request and result without locking the physics thread.
  std::atomic<Operation> pending_{ Operation::kIdle };
  double height_{};
  bool accepted_{};

  rclcpp::Node node_;
  rclcpp::ServiceBase::SharedPtr enable_;
  rclcpp::ServiceBase::SharedPtr move_;
  rclcpp::ServiceBase::SharedPtr release_;
  rclcpp::ServiceBase::SharedPtr resume_;
  rclcpp::executors::SingleThreadedExecutor executor_;
  std::jthread thread_;
};
}  // namespace robot_motion_hardware
