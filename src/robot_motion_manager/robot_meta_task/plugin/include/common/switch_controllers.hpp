#pragma once

#include <behaviortree_cpp/bt_factory.h>

#include <memory>

namespace robot_meta_task
{
class TaskResources;
struct TaskContext;

// Resources must outlive the factory and all trees created from it.
void register_switch_controllers(BT::BehaviorTreeFactory& factory, TaskResources& resources,
                                 std::shared_ptr<TaskContext> context = {});
}  // namespace robot_meta_task
