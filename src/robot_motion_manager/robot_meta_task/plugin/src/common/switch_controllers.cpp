#include <common/switch_controllers.hpp>
#include <robot_meta_task/task_resources.hpp>
#include <robot_meta_task/task_runner.hpp>

#include <behaviortree_cpp/action_node.h>

#include <functional>
#include <utility>

namespace robot_meta_task
{
namespace
{
class SwitchControllers final : public BT::StatefulActionNode
{
public:
  SwitchControllers(const std::string& name, const BT::NodeConfig& config, TaskResources& resources,
                    std::shared_ptr<TaskContext> context)
    : BT::StatefulActionNode(name, config), resources_(resources), context_(std::move(context))
  {
  }

  static BT::PortsList providedPorts()
  {
    return { BT::InputPort<std::vector<std::string>>("activate", "Controller names separated by semicolons"),
             BT::InputPort<std::vector<std::string>>("deactivate", "Omit to replace fully covered command owners"),
             BT::OutputPort<std::string>("message", "Reason for a rejected or failed switch") };
  }

private:
  BT::NodeStatus fail(const std::string& reason)
  {
    if(context_)
    {
      context_->failure_reason = reason;
    }
    if(config().output_ports.contains("message"))
    {
      setOutput("message", reason);
    }
    return BT::NodeStatus::FAILURE;
  }

  BT::NodeStatus onStart() override
  {
    if(context_)
    {
      context_->current_stage = name();
    }
    if(config().output_ports.contains("message"))
    {
      setOutput("message", std::string{});
    }
    robot_common::ControllerSwitchRequest request;
    for(const std::string port : { "activate", "deactivate" })
    {
      if(!config().input_ports.contains(port))
      {
        continue;
      }
      auto& names = port == "activate" ? request.activate : request.deactivate;
      if(const auto input = getInput(port, names); !input)
      {
        return fail(input.error());
      }
      for(auto& entry : names)
      {
        const auto first = entry.find_first_not_of(" \t\r\n");
        if(first == std::string::npos)
        {
          return fail("Empty controller name in " + port);
        }
        entry = entry.substr(first, entry.find_last_not_of(" \t\r\n") - first + 1);
      }
    }
    if(request.activate.empty() && request.deactivate.empty())
    {
      return fail("SwitchControllers requires activate or deactivate");
    }

    request.auto_deactivate = !config().input_ports.contains("deactivate");
    connection_version_ = resources_.connection_version();
    const auto result = resources_.switch_controllers(request);
    request_id_ = result.request_id;
    if(request_id_ == 0)
    {
      return fail(result.message.empty() ? "Controller switch rejected" : result.message);
    }
    return status_from(result);
  }

  BT::NodeStatus onRunning() override
  {
    // A restarted manager can reuse an ID from the previous run.
    if(resources_.connection_version() != connection_version_)
    {
      return fail("Task resources changed during controller switch");
    }
    const auto result = resources_.switch_result(request_id_);
    if(!result || result->request_id != request_id_)
    {
      return fail("Controller switch result unavailable for request " + std::to_string(request_id_));
    }
    return status_from(*result);
  }

  BT::NodeStatus status_from(const robot_common::ControllerSwitchResult& result)
  {
    if(!result.finished())
    {
      return BT::NodeStatus::RUNNING;
    }
    if(result.status == robot_common::ControllerSwitchStatus::kSucceeded)
    {
      return BT::NodeStatus::SUCCESS;
    }
    return fail(result.message.empty() ? "Controller switch failed" : result.message);
  }

  void onHalted() override
  {
    // The manager has no cancellation API. Halting only stops observation of this request.
    request_id_ = 0;
  }

  TaskResources& resources_;
  std::shared_ptr<TaskContext> context_;
  std::uint64_t request_id_{};
  std::size_t connection_version_{};
};
}  // namespace

void register_switch_controllers(BT::BehaviorTreeFactory& factory, TaskResources& resources,
                                 std::shared_ptr<TaskContext> context)
{
  factory.registerNodeType<SwitchControllers>("SwitchControllers", std::ref(resources), std::move(context));
}
}  // namespace robot_meta_task
