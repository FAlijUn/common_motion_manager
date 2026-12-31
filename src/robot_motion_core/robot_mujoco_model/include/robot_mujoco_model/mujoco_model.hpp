#pragma once

#include <mujoco/mujoco.h>
#include <robot_model_interface/robot_model.hpp>

#include <filesystem>
#include <memory>
#include <string>
#include <vector>

namespace robot_mujoco_model
{
class MujocoModel
{
public:
  explicit MujocoModel(const robot_model_interface::RobotDescription& description,
                       const std::vector<std::string>& imu_frames = {});
  const mjModel& model() const { return *model_; }
  mjData& data() { return *data_; }
  const mjData& data() const { return *data_; }
  // Set the physics step in seconds before starting the simulation thread.
  void set_timestep(double seconds);
  void reset();
  void step() { mj_step(model_.get(), data_.get()); }
  void save(const std::filesystem::path& path) const;

private:
  std::unique_ptr<mjModel, decltype(&mj_deleteModel)> model_{nullptr, mj_deleteModel};
  std::unique_ptr<mjData, decltype(&mj_deleteData)> data_{nullptr, mj_deleteData};
};
}  // namespace robot_mujoco_model
