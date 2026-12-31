#include <robot_controller_manager/robot_controller_manager.hpp>

#include <algorithm>
#include <exception>
#include <set>
#include <string_view>

namespace robot_controller_manager
{
namespace
{
// Kahn's algorithm with input indices as the tie-breaker. Keep the remaining predecessors
// so a failure can report an actual cycle rather than every controller blocked by it.
class DependencyGraph
{
public:
  explicit DependencyGraph(std::size_t size) : predecessors_(size), successors_(size)
  {
  }

  void add_edge(std::size_t before, std::size_t after)
  {
    if(predecessors_[after].insert(before).second)
    {
      successors_[before].push_back(after);
    }
  }

  bool sort(std::vector<ControllerInfo*>& controllers, std::string& error)
  {
    std::set<std::size_t> ready;
    for(std::size_t i = 0; i < controllers.size(); ++i)
    {
      if(predecessors_[i].empty())
      {
        ready.insert(i);
      }
    }
    std::vector<ControllerInfo*> sorted;
    sorted.reserve(controllers.size());
    while(!ready.empty())
    {
      const auto index = *ready.begin();
      ready.erase(ready.begin());
      sorted.push_back(controllers[index]);
      for(const auto next : successors_[index])
      {
        predecessors_[next].erase(index);
        if(predecessors_[next].empty())
        {
          ready.insert(next);
        }
      }
    }
    if(sorted.size() != controllers.size())
    {
      const auto blocked = std::ranges::find_if(predecessors_, [](const auto& deps) { return !deps.empty(); });
      auto index = static_cast<std::size_t>(blocked - predecessors_.begin());
      // After N predecessor steps the cursor must be inside a cycle.
      for(std::size_t i = 0; i < controllers.size(); ++i)
      {
        index = *predecessors_[index].begin();
      }
      const auto first = index;
      error = "Controller dependency cycle: " + controllers[index]->name;
      do
      {
        index = *predecessors_[index].begin();
        error += " -> " + controllers[index]->name;
      } while(index != first);
      return false;
    }
    controllers.swap(sorted);
    return true;
  }

private:
  std::vector<std::set<std::size_t>> predecessors_;
  std::vector<std::vector<std::size_t>> successors_;
};
}  // namespace

bool RobotControllerManager::build_switch_order(const ControllerSwitchRequest& request, ControllerSwitchPlan& plan,
                                                std::string& error)
{
  plan = {};
  if(!validate_switch_request(request, error))
  {
    return false;
  }

  // Only registered reference keys create edges. A hardware joint can share a controller's prefix.
  std::map<std::string_view, const ControllerInfo*> providers;
  for(const auto& [name, info] : controllers_)
  {
    for(const auto& key : info.reference_interfaces)
    {
      providers.emplace(key, &info);
    }
  }

  plan.next_active_controllers = active_controllers_;
  for(const auto& name : request.deactivate)
  {
    auto* info = &controllers_.at(name);
    if(std::erase(plan.next_active_controllers, info) != 0)
    {
      plan.deactivate.push_back(info);
    }
  }
  for(const auto& name : request.activate)
  {
    auto* info = &controllers_.at(name);
    if(std::ranges::find(active_controllers_, info) != active_controllers_.end())
    {
      continue;
    }
    plan.next_active_controllers.push_back(info);
    if(!info->has_assigned_interfaces())
    {
      try
      {
        plan.command_configs.emplace(info, info->controller->command_interface_configuration());
      }
      catch(const std::exception& exception)
      {
        error = "Cannot resolve interfaces for '" + name + "': " + exception.what();
        return false;
      }
    }
  }

  if(request.auto_deactivate && request.deactivate.empty())
  {
    // Use the same configuration snapshot as validation. ALL must never imply a takeover.
    std::set<std::string_view> requested;
    for(const auto& [info, config] : plan.command_configs)
    {
      if(config.type == controller_interface::interface_configuration_type::INDIVIDUAL)
      {
        requested.insert(config.names.begin(), config.names.end());
      }
    }
    for(auto* owner : active_controllers_)
    {
      const auto& loans = owner->command_interfaces;
      const auto covered = [&](const auto& key) { return requested.contains(key); };
      if(std::ranges::find(request.activate, owner->name) != request.activate.end() ||
         std::ranges::none_of(loans, covered))
      {
        continue;
      }
      // A controller releases all its loans together. Never silently abandon the rest of a group.
      const auto missing = std::ranges::find_if_not(loans, covered);
      if(missing != loans.end())
      {
        error = "Cannot automatically deactivate '" + owner->name + "': no replacement for '" + *missing + "'";
        return false;
      }
      plan.deactivate.push_back(owner);
      std::erase(plan.next_active_controllers, owner);
    }
  }
  const auto retained = active_controllers_.size() - plan.deactivate.size();

  const auto order = [&](std::vector<ControllerInfo*>& nodes, bool stopping) {
    DependencyGraph graph(nodes.size());
    std::map<const ControllerInfo*, std::size_t> indices;
    for(std::size_t i = 0; i < nodes.size(); ++i)
    {
      indices.emplace(nodes[i], i);
    }
    for(std::size_t consumer = 0; consumer < nodes.size(); ++consumer)
    {
      const auto* info = nodes[consumer];
      const auto config = plan.command_configs.find(info);
      if(config != plan.command_configs.end() &&
         config->second.type != controller_interface::interface_configuration_type::INDIVIDUAL)
      {
        // ALL expands at assignment, after earlier providers have exposed their references.
        continue;
      }
      // Existing loans are authoritative even for an empty ALL selection.
      const auto& commands = config == plan.command_configs.end() ? info->command_interfaces : config->second.names;
      for(const auto& key : commands)
      {
        const auto it = providers.find(key);
        if(it == providers.end())
        {
          continue;
        }
        const auto* provider = it->second;
        const auto found = indices.find(provider);
        if(found == indices.end())
        {
          if(stopping)
          {
            continue;  // This provider remains active.
          }
          error = "Controller '" + info->name + "' requires inactive provider '" + provider->name +
                  "' for reference '" + key + "'";
          return false;
        }
        const auto index = found->second;
        if(stopping)
        {
          graph.add_edge(consumer, index);
        }
        else
        {
          graph.add_edge(index, consumer);
        }
      }
    }
    return graph.sort(nodes, error);
  };

  if(!order(plan.next_active_controllers, false) || !order(plan.deactivate, true))
  {
    return false;
  }
  // Retained controllers are already in dependency order and win ties over all new nodes.
  plan.activate.assign(plan.next_active_controllers.begin() + retained, plan.next_active_controllers.end());
  // Capture the actual loans before handing off the plan. Restoring ALL by querying available
  // interfaces again could pick up references that were not present at the original activation.
  plan.previous_active_controllers = active_controllers_;
  plan.steps.reserve(plan.deactivate.size() + plan.activate.size());
  const auto append_steps = [&](const auto& controllers, bool activate) {
    for(auto* info : controllers)
    {
      plan.steps.push_back({ info, activate, { info->command_interfaces, info->state_interfaces }, std::nullopt });
    }
  };
  append_steps(plan.deactivate, false);
  append_steps(plan.activate, true);
  return true;
}
}  // namespace robot_controller_manager
