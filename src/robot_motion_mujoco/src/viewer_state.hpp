#pragma once

#include <robot_mujoco_interfaces/msg/mujoco_state.hpp>
#include <mujoco/mujoco.h>

#include <algorithm>
#include <cmath>

namespace robot_motion_mujoco
{
// Validate the entire frame before touching the last displayed pose.
inline bool apply_state(const mjModel& model, mjData& data, const robot_mujoco_interfaces::msg::MujocoState& frame)
{
  const auto finite = [](double value) { return std::isfinite(value); };
  if(frame.qpos.size() != static_cast<std::size_t>(model.nq) ||
     frame.qvel.size() != static_cast<std::size_t>(model.nv) || !finite(frame.time) ||
     !std::ranges::all_of(frame.qpos, finite) || !std::ranges::all_of(frame.qvel, finite))
  {
    return false;
  }
  for(int i = 0; i < model.njnt; ++i)
  {
    const int type = model.jnt_type[i];
    if(type == mjJNT_FREE || type == mjJNT_BALL)
    {
      const auto offset = model.jnt_qposadr[i] + (type == mjJNT_FREE ? 3 : 0);
      if(std::abs(mju_norm(frame.qpos.data() + offset, 4) - 1.0) > 1e-4)
      {
        return false;
      }
    }
  }

  data.time = frame.time;
  std::copy(frame.qpos.begin(), frame.qpos.end(), data.qpos);
  std::copy(frame.qvel.begin(), frame.qvel.end(), data.qvel);
  mj_forward(&model, &data);
  return true;
}
}  // namespace robot_motion_mujoco
