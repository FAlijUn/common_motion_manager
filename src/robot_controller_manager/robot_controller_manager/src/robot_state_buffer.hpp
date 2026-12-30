#pragma once

#include <hardware_interface/resource_manager.hpp>
#include <robot_common/robot_state_reader.hpp>
#include <robot_common/triple_buffer.hpp>

#include <atomic>
#include <cstdint>
#include <string>
#include <vector>

namespace robot_controller_manager
{
class RobotStateBuffer final : public robot_common::RobotStateReader
{
public:
  RobotStateBuffer(hardware_interface::ResourceManager& hardware, std::vector<std::string> names);

  // Only the control thread accesses hardware after startup.
  void publish();
  void close() noexcept;

private:
  const robot_common::RobotState* try_acquire() noexcept override;

  struct Joint
  {
    hardware_interface::LoanedStateInterface position;
    hardware_interface::LoanedStateInterface velocity;
    hardware_interface::LoanedStateInterface effort;
  };

  std::vector<Joint> joints_;
  robot_common::TripleBuffer<robot_common::RobotState> buffer_;
  std::uint64_t sequence_{};
  std::atomic<bool> open_{ true };
};
}  // namespace robot_controller_manager
