#pragma once

#include <cstdint>
#include <string>
#include <vector>

namespace robot_controller_manager
{
// Controller instance names, not plugin names. Both lists form a single request.
struct ControllerSwitchRequest
{
  std::vector<std::string> activate;
  std::vector<std::string> deactivate;
};

enum class ControllerSwitchStatus
{
  kPending,
  kRunning,
  kSucceeded,
  kFailed
};

// A task-side snapshot. Request ID zero means the submission was rejected.
struct ControllerSwitchResult
{
  std::uint64_t request_id{};
  ControllerSwitchStatus status{ ControllerSwitchStatus::kFailed };
  std::string message;

  bool finished() const noexcept
  {
    return status == ControllerSwitchStatus::kSucceeded || status == ControllerSwitchStatus::kFailed;
  }
};
}  // namespace robot_controller_manager
