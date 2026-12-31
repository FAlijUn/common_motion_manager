#pragma once

namespace robot_common
{
// Numeric values are part of the chained controller reference interface.
enum class ControlMode
{
  kDirect = 0,
  kRuckig = 1,
  kJtc = 2
};
}  // namespace robot_common
