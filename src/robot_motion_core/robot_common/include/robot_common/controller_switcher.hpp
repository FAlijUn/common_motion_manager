#pragma once

#include <cstdint>
#include <optional>
#include <string>
#include <vector>

namespace robot_common
{
// Controller instance names, not plugin names. Both lists form a single request.
struct ControllerSwitchRequest
{
  std::vector<std::string> activate;
  std::vector<std::string> deactivate;
  // With no explicit stop list, allow complete replacement of active command owners.
  bool auto_deactivate{ false };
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

// Submit once from the task thread and poll on later ticks. No call waits for a control cycle.
class ControllerSwitcher
{
public:
  virtual ~ControllerSwitcher() = default;
  [[nodiscard]] virtual ControllerSwitchResult switch_controllers(const ControllerSwitchRequest& request) = 0;
  [[nodiscard]] virtual std::optional<ControllerSwitchResult> switch_result(std::uint64_t request_id) const = 0;
};
}  // namespace robot_common
