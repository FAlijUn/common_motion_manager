#pragma once

#include <mujoco/mujoco.h>
#include <robot_model_interface/robot_model.hpp>

#include <filesystem>
#include <memory>

namespace robot_motion_mujoco
{
class MujocoModel
{
public:
  explicit MujocoModel(const robot_model_interface::RobotDescription& description);
  const mjModel& model() const { return *model_; }
  mjData& data() { return *data_; }
  const mjData& data() const { return *data_; }
  void reset();
  void step() { mj_step(model_.get(), data_.get()); }
  void save(const std::filesystem::path& path) const;

private:
  std::unique_ptr<mjModel, decltype(&mj_deleteModel)> model_{nullptr, mj_deleteModel};
  std::unique_ptr<mjData, decltype(&mj_deleteData)> data_{nullptr, mj_deleteData};
};
}  // namespace robot_motion_mujoco
