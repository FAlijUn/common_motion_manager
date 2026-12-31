#include <home/home.hpp>
#include <common/switch_controllers.hpp>
#include <robot_meta_task/task_factory.hpp>

#include <ament_index_cpp/get_package_share_directory.hpp>
#include <behaviortree_cpp/action_node.h>
#include <robot_config/config_load.hpp>
#include <yaml-cpp/yaml.h>

#include <algorithm>
#include <cmath>
#include <set>
#include <stdexcept>
#include <unordered_set>
#include <utility>

namespace robot_meta_task
{
namespace
{
std::filesystem::path share()
{
  return ament_index_cpp::get_package_share_directory("robot_meta_task");
}

double positive(const YAML::Node& pose, const char* key)
{
  const double value = pose[key].as<double>();
  if(!std::isfinite(value) || value <= 0)
  {
    throw std::invalid_argument(std::string("Invalid home.") + key);
  }
  return value;
}

std::chrono::nanoseconds duration(const YAML::Node& pose, const char* key, bool allow_zero = false)
{
  const auto seconds = pose[key].as<double>();
  if(allow_zero && seconds == 0.0)
  {
    return std::chrono::nanoseconds::zero();
  }
  if(!std::isfinite(seconds) || seconds < 1e-9 ||
     seconds >= std::chrono::duration<double>(std::chrono::nanoseconds::max()).count())
  {
    throw std::invalid_argument(std::string("Invalid home duration: ") + key);
  }
  return std::chrono::duration_cast<std::chrono::nanoseconds>(std::chrono::duration<double>(seconds));
}

bool actuated(const urdf::JointConstSharedPtr& joint)
{
  return joint && !joint->mimic &&
         (joint->type == urdf::Joint::REVOLUTE || joint->type == urdf::Joint::CONTINUOUS ||
          joint->type == urdf::Joint::PRISMATIC);
}

void load_group(const urdf::Model& model, const std::string& name, const robot_config::RobotGroup& group,
                const robot_config::ControllerConfig& config, const YAML::Node& joints,
                std::unordered_set<std::string>& claimed, HomePose& pose)
{
  if(group.optional && std::none_of(config.joints.begin(), config.joints.end(),
                                    [&](const auto& joint) { return model.getJoint(joint) != nullptr; }))
  {
    return;
  }
  if(!joints || !joints.IsMap() || joints.size() != config.joints.size())
  {
    throw std::invalid_argument("Missing or incomplete Home targets for " + name);
  }
  JointGroupTarget targets;
  targets.controller = group.controller;
  targets.joints.reserve(config.joints.size());
  for(const auto& joint_name : config.joints)
  {
    const auto joint = model.getJoint(joint_name);
    const auto values = joints[joint_name];
    if(!actuated(joint) || !joint->limits || !values || !values.IsMap() || !claimed.insert(joint_name).second)
    {
      throw std::invalid_argument("Missing, invalid or duplicate home joint: " + joint_name);
    }
    JointTarget target{ joint_name, values["position"].as<double>(), values["kp"].as<double>(),
                        values["kd"].as<double>(), values["effort"] ? values["effort"].as<double>() : 0.0 };
    if(!std::isfinite(target.position) || std::abs(target.position) > config.max_position ||
       (joint->type != urdf::Joint::CONTINUOUS &&
        (target.position < joint->limits->lower || target.position > joint->limits->upper)) ||
       !std::isfinite(target.kp) || target.kp <= 0 || target.kp > config.max_kp || !std::isfinite(target.kd) ||
       target.kd < 0 || target.kd > config.max_kd || !std::isfinite(target.effort) ||
       std::abs(target.effort) > std::min(config.max_effort, joint->limits->effort))
    {
      throw std::invalid_argument("Home target outside limits: " + joint_name);
    }
    targets.joints.push_back(std::move(target));
  }
  pose.groups.emplace(name, std::move(targets));
}

// Shared only by the stages of one Home tree. The runner stays independent of joint control.
struct HomeExecution
{
  static constexpr auto state_timeout = std::chrono::milliseconds(100);

  struct Group
  {
    Group(TaskResources& resources, const JointGroupTarget& target)
      : motion(resources, target, state_timeout), goal(target.joints), initial(target.joints)
    {
    }

    JointMotion motion;
    const std::vector<JointTarget>& goal;
    std::vector<JointTarget> initial;
    double minimum_duration{};
    bool active{};
  };

  HomeExecution(TaskResources& resources, HomePose pose) : resources(resources), pose(std::move(pose))
  {
  }

  void require_feedback() const
  {
    const auto* state = resources.read_state();
    if(!state || state->is_stale(state_timeout))
    {
      throw std::runtime_error("Missing or stale robot state for Home");
    }
  }

  std::vector<std::string> required_controllers() const
  {
    // Only instantiated MoveToHome stages participate, including groups held during the first stage.
    std::set<std::string> controllers;
    for(const auto& [name, group] : groups)
    {
      const auto& target = pose.groups.at(name).controller;
      const auto route = pose.passthrough_by_controller.find(target);
      if(route == pose.passthrough_by_controller.end())
      {
        throw std::invalid_argument("Missing Home pass-through controller for " + target);
      }
      controllers.insert(route->second);
    }
    return { controllers.begin(), controllers.end() };
  }

  TaskResources& resources;
  HomePose pose;
  std::map<std::string, Group> groups;
  std::chrono::nanoseconds elapsed{};
  bool started{};
};

class MoveToHome final : public BT::StatefulActionNode
{
public:
  MoveToHome(const std::string& name, const BT::NodeConfig& config, std::shared_ptr<TaskContext> context,
             std::shared_ptr<HomeExecution> execution)
    : BT::StatefulActionNode(name, config), context_(std::move(context)), execution_(std::move(execution))
  {
    stage_ = getInput<std::string>("stage").value();
    const auto& pose = execution_->pose;
    const auto stage = pose.stages.find(stage_);
    if(stage == pose.stages.end())
    {
      throw std::invalid_argument("Unknown Home stage: " + stage_);
    }
    minimum_duration_ = stage->second.minimum_duration;
    for(const auto& group : stage->second.groups)
    {
      const auto& target = pose.groups.at(group);
      auto [entry, inserted] = execution_->groups.try_emplace(group, execution_->resources, target);
      if(!inserted)
      {
        throw std::invalid_argument("Duplicate group in Home tree: " + group);
      }
      entry->second.minimum_duration = std::chrono::duration<double>(minimum_duration_).count();
      selected_.push_back(&entry->second);
    }
  }

  static BT::PortsList providedPorts()
  {
    return { BT::InputPort<std::string>("stage") };
  }

private:
  bool settled() const
  {
    bool ready = true;
    for(const auto& [name, group] : execution_->groups)
    {
      if(group.active &&
         !group.motion.settled(group.goal, execution_->pose.position_tolerance, execution_->pose.velocity_tolerance))
      {
        ready = false;
      }
    }
    return ready;
  }

  void command()
  {
    // Refresh completed stages too, so their controller watchdogs remain armed.
    for(auto& [name, group] : execution_->groups)
    {
      group.motion.command(group.active ? group.goal : group.initial, execution_->pose.control_mode,
                           group.minimum_duration);
    }
  }

  BT::NodeStatus onStart() override
  {
    if(selected_.empty())
    {
      return BT::NodeStatus::SUCCESS;
    }
    context_->current_stage = stage_;
    for(auto* group : selected_)
    {
      group->active = true;
    }
    if(!execution_->started)
    {
      execution_->require_feedback();
      for(auto& [name, group] : execution_->groups)
      {
        if(!group.active)
        {
          group.motion.capture_positions(group.initial);
        }
      }
      execution_->started = true;
    }
    stage_start_ = execution_->elapsed;
    stable_ = std::chrono::nanoseconds::zero();
    at_goal_ = settled();
    command();
    return BT::NodeStatus::RUNNING;
  }

  BT::NodeStatus onRunning() override
  {
    const auto& pose = execution_->pose;
    execution_->require_feedback();
    execution_->elapsed += context_->period;
    const bool ready = settled();
    stable_ = at_goal_ && ready ? stable_ + context_->period : std::chrono::nanoseconds::zero();
    at_goal_ = ready;
    const bool complete = execution_->elapsed - stage_start_ >= minimum_duration_ && stable_ >= pose.settle_time;
    if(execution_->elapsed > pose.timeout || (execution_->elapsed == pose.timeout && !complete))
    {
      throw std::runtime_error("Home timed out during " + stage_);
    }
    // Sequence starts the next stage in this tick. Let it fill the entire frame once.
    if(!complete || std::all_of(execution_->groups.begin(), execution_->groups.end(),
                                [](const auto& entry) { return entry.second.active; }))
    {
      command();
    }
    return complete ? BT::NodeStatus::SUCCESS : BT::NodeStatus::RUNNING;
  }

  void onHalted() override
  {
    for(auto& [name, group] : execution_->groups)
    {
      group.motion.clear();
    }
  }

  std::shared_ptr<TaskContext> context_;
  std::shared_ptr<HomeExecution> execution_;
  std::string stage_;
  std::vector<HomeExecution::Group*> selected_;
  std::chrono::nanoseconds minimum_duration_{};
  std::chrono::nanoseconds stage_start_{};
  std::chrono::nanoseconds stable_{};
  bool at_goal_{};
};
}  // namespace

std::filesystem::path home_pose_path(const std::string& robot_body)
{
  const std::filesystem::path body(robot_body);
  if(body.empty() || body.has_parent_path() || body == "." || body == "..")
  {
    throw std::invalid_argument("Invalid robot.robot_body for Home: " + robot_body);
  }
  return share() / "config" / body / "home.yaml";
}

HomePose load_home_pose(const urdf::Model& model, const std::filesystem::path& file)
{
  const auto body = robot_config::ConfigLoad::load_robot_config().robot_body;
  const auto directory = robot_config::ConfigLoad::body_config_directory(body);
  const auto path = file.empty() ? home_pose_path(body) : file;
  try
  {
    const auto home = YAML::LoadFile(path.string())["home"];
    if(!home.IsMap() || !home["targets"].IsMap())
    {
      throw std::invalid_argument("Expected a home.targets mapping");
    }
    // Older custom poses select groups but inherit the stage layout from the robot.
    const auto stages = !file.empty() && home["groups"] && !home["stages"] ?
                            YAML::LoadFile(home_pose_path(body).string())["home"]["stages"] :
                            home["stages"];
    if(!stages.IsMap() || stages.size() == 0)
    {
      throw std::invalid_argument("Expected nonempty home.stages");
    }
    HomePose pose;
    if(const auto mode = home["control_mode"])
    {
      const auto name = mode.as<std::string>("");
      if(name == "jtc")
      {
        pose.control_mode = robot_common::ControlMode::kJtc;
      }
      else if(name != "ruckig")
      {
        throw std::invalid_argument("home.control_mode must be ruckig or jtc");
      }
    }
    pose.position_tolerance = positive(home, "position_tolerance");
    pose.velocity_tolerance = positive(home, "velocity_tolerance");
    pose.settle_time = duration(home, "settle_time");
    pose.timeout = duration(home, "timeout");
    if(pose.settle_time > pose.timeout)
    {
      throw std::invalid_argument("Home settle time exceeds timeout");
    }
    const auto mapping = robot_config::ConfigLoad::load_robot_groups(directory / "robot_groups.yaml");
    for(const auto& [name, route] : mapping.passthrough_controllers)
    {
      for(const auto& controller : route.controllers)
      {
        pose.passthrough_by_controller.emplace(controller, name);
      }
    }
    std::unordered_set<std::string> selected;
    if(const auto filter = home["groups"])
    {
      if(!filter.IsSequence() || filter.size() == 0)
      {
        throw std::invalid_argument("Expected nonempty home.groups");
      }
      for(const auto& item : filter)
      {
        if(!selected.insert(item.as<std::string>()).second)
        {
          throw std::invalid_argument("Duplicate Home group: " + item.as<std::string>());
        }
      }
    }
    std::unordered_set<std::string> assigned;
    std::unordered_set<std::string> claimed;
    for(const auto& stage : stages)
    {
      const auto key = stage.first.as<std::string>();
      auto [entry, inserted] = pose.stages.try_emplace(key);
      // A sequence is the legacy form without a minimum duration.
      const auto groups = stage.second.IsMap() ? stage.second["groups"] : stage.second;
      if(!inserted || key.empty() || !groups.IsSequence())
      {
        throw std::invalid_argument("Invalid or duplicate Home stage: " + key);
      }
      if(stage.second.IsMap() && stage.second["minimum_duration"])
      {
        entry->second.minimum_duration = duration(stage.second, "minimum_duration", true);
      }
      if(pose.control_mode == robot_common::ControlMode::kJtc && entry->second.minimum_duration.count() == 0)
      {
        throw std::invalid_argument("Home jtc requires a positive minimum_duration for " + key);
      }
      for(const auto& item : groups)
      {
        const auto name = item.as<std::string>();
        const auto group = mapping.groups.find(name);
        if(group == mapping.groups.end() || !assigned.insert(name).second)
        {
          throw std::invalid_argument("Unknown or duplicate Home group: " + name);
        }
        if(!selected.empty() && !selected.contains(name))
        {
          continue;
        }
        const auto controller = robot_config::ConfigLoad::load_controller_config(
            group->second.controller, directory / "joint_command_controller_config.yaml");
        load_group(model, name, group->second, controller, home["targets"][name], claimed, pose);
        if(pose.groups.contains(name))
        {
          if(pose.control_mode == robot_common::ControlMode::kRuckig && !controller.trajectory.has_ruckig_limits())
          {
            throw std::invalid_argument("Home requires Ruckig limits for " + group->second.controller);
          }
          entry->second.groups.push_back(name);
        }
      }
    }
    for(const auto& name : selected)
    {
      if(!assigned.contains(name))
      {
        throw std::invalid_argument("No Home stage for group: " + name);
      }
    }
    if(pose.groups.empty())
    {
      throw std::invalid_argument("No active home joints");
    }
    return pose;
  }
  catch(const std::exception& error)
  {
    throw std::invalid_argument(path.string() + ": " + error.what());
  }
}

namespace
{
HomePose select_home_groups(HomePose pose, const nlohmann::json& parameters)
{
  if(parameters.empty())
  {
    return pose;
  }
  const auto groups = parameters.find("groups");
  if(parameters.size() != 1 || groups == parameters.end() || !groups->is_array() || groups->empty())
  {
    throw std::invalid_argument("Home accepts only a nonempty groups array or an empty object");
  }
  std::unordered_set<std::string> selected;
  for(const auto& item : *groups)
  {
    if(!item.is_string())
    {
      throw std::invalid_argument("Home group names must be strings");
    }
    const auto& name = item.get_ref<const std::string&>();
    if(!pose.groups.contains(name))
    {
      throw std::invalid_argument("Unavailable Home group: " + name);
    }
    if(!selected.insert(name).second)
    {
      throw std::invalid_argument("Duplicate Home group: " + name);
    }
  }
  std::erase_if(pose.groups, [&](const auto& entry) { return !selected.contains(entry.first); });
  for(auto& [key, stage] : pose.stages)
  {
    std::erase_if(stage.groups, [&](const auto& name) { return !selected.contains(name); });
  }
  return pose;
}

std::unique_ptr<TaskRunner> build_home_tree(TaskResources& resources, HomePose pose,
                                            const std::filesystem::path& tree_file)
{
  auto execution = std::make_shared<HomeExecution>(resources, std::move(pose));
  auto context = std::make_shared<TaskContext>();
  BT::BehaviorTreeFactory factory;
  factory.registerSimpleAction("PrepareHome", [execution](BT::TreeNode& node) {
    execution->require_feedback();
    const auto output = node.setOutput("controllers", execution->required_controllers());
    if(!output)
    {
      throw std::runtime_error(output.error());
    }
    return BT::NodeStatus::SUCCESS;
  }, { BT::OutputPort<std::vector<std::string>>("controllers") });
  register_switch_controllers(factory, resources, context);
  factory.registerNodeType<MoveToHome>("MoveToHome", context, execution);
  const auto tree = share() / "xml/home" / (tree_file.empty() ? "home.xml" : tree_file);
  auto runner = std::make_unique<TaskRunner>(factory, tree, std::move(context));
  if(tree_file.empty() && execution->groups.size() != execution->pose.groups.size())
  {
    throw std::invalid_argument("Some selected Home groups have no matching subtree in " + tree.string());
  }
  if(execution->groups.empty())
  {
    throw std::invalid_argument("No active groups in Home tree: " + tree.string());
  }
  return runner;
}
}  // namespace

void register_home_task(TaskFactory& factory, const urdf::Model& model)
{
  factory.register_task("home",
                        [pose = load_home_pose(model)](const nlohmann::json& parameters, TaskResources& resources) {
                          return build_home_tree(resources, select_home_groups(pose, parameters), {});
                        });
}

std::unique_ptr<TaskRunner> make_home_task(TaskResources& resources, const urdf::Model& model,
                                           const std::filesystem::path& file, const std::filesystem::path& tree_file)
{
  return build_home_tree(resources, load_home_pose(model, file), tree_file);
}
}  // namespace robot_meta_task
