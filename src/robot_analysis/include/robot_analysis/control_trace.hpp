#pragma once

#include <memory>
#include <string>
#include <hardware_interface/resource_manager.hpp>

namespace robot_analysis
{
// A single control-loop thread produces samples. Open/reset/destroy with that thread stopped.
class ControlTrace
{
public:
  static std::unique_ptr<ControlTrace> open(const hardware_interface::ResourceManager& resources);
  ~ControlTrace();
  const std::string& path() const noexcept;

  void after_read(bool success);
  void before_write();
  void discard_command() noexcept;

private:
  struct Impl;
  explicit ControlTrace(std::unique_ptr<Impl> impl);
  std::unique_ptr<Impl> impl_;
};
}  // namespace robot_analysis
