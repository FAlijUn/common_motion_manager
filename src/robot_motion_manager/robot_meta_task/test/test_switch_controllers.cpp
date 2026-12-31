#include <common/switch_controllers.hpp>
#include <robot_meta_task/task_resources.hpp>
#include <robot_meta_task/task_runner.hpp>

#include <gtest/gtest.h>

#include <thread>

namespace
{
class Switcher final : public robot_common::ControllerSwitcher
{
public:
  robot_common::ControllerSwitchResult switch_controllers(const robot_common::ControllerSwitchRequest& request) override
  {
    requests.push_back(request);
    return submission;
  }

  std::optional<robot_common::ControllerSwitchResult> switch_result(std::uint64_t id) const override
  {
    polls.push_back(id);
    return result;
  }

  std::vector<robot_common::ControllerSwitchRequest> requests;
  mutable std::vector<std::uint64_t> polls;
  robot_common::ControllerSwitchResult submission{ 17, robot_common::ControllerSwitchStatus::kPending, {} };
  std::optional<robot_common::ControllerSwitchResult> result{ submission };
};

class SwitchControllersTest : public testing::Test
{
protected:
  void SetUp() override
  {
    resources.connect_controller_switcher(switcher);
    robot_meta_task::register_switch_controllers(factory, resources, context);
  }

  BT::Tree tree(const std::string& xml)
  {
    return factory.createTreeFromText(R"(<root BTCPP_format="4"><BehaviorTree ID="Test">)" + xml +
                                      "</BehaviorTree></root>");
  }

  std::shared_ptr<Switcher> switcher = std::make_shared<Switcher>();
  std::shared_ptr<robot_meta_task::TaskContext> context = std::make_shared<robot_meta_task::TaskContext>();
  robot_meta_task::TaskResources resources;
  BT::BehaviorTreeFactory factory;
};

TEST_F(SwitchControllersTest, SubmitsOnceAndAdvancesSequenceOnlyAfterSuccess)
{
  auto bt = tree(R"(<Sequence>
    <SwitchControllers name="handoff" activate="{start}" deactivate="left; right"/>
    <SwitchControllers activate="next"/>
  </Sequence>)");
  bt.rootBlackboard()->set("start", std::vector<std::string>{ "both" });
  EXPECT_EQ(bt.tickExactlyOnce(), BT::NodeStatus::RUNNING);
  EXPECT_EQ(context->current_stage, "handoff");
  EXPECT_TRUE(switcher->polls.empty());
  ASSERT_EQ(switcher->requests.size(), 1u);
  EXPECT_EQ(switcher->requests[0].activate, std::vector<std::string>{ "both" });
  EXPECT_EQ(switcher->requests[0].deactivate, (std::vector<std::string>{ "left", "right" }));
  EXPECT_FALSE(switcher->requests[0].auto_deactivate);
  EXPECT_EQ(bt.tickExactlyOnce(), BT::NodeStatus::RUNNING);
  switcher->result->status = robot_common::ControllerSwitchStatus::kRunning;
  EXPECT_EQ(bt.tickExactlyOnce(), BT::NodeStatus::RUNNING);
  EXPECT_EQ(switcher->requests.size(), 1u);
  switcher->result->status = robot_common::ControllerSwitchStatus::kSucceeded;
  switcher->submission = { 18, robot_common::ControllerSwitchStatus::kSucceeded, {} };
  EXPECT_EQ(bt.tickExactlyOnce(), BT::NodeStatus::SUCCESS);
  EXPECT_EQ(switcher->polls, (std::vector<std::uint64_t>{ 17, 17, 17 }));
  ASSERT_EQ(switcher->requests.size(), 2u);
  EXPECT_TRUE(switcher->requests[1].deactivate.empty());
  EXPECT_TRUE(switcher->requests[1].auto_deactivate);
  EXPECT_FALSE(resources.has_motion_targets());
}

TEST_F(SwitchControllersTest, MissingOrInvalidInputsCannotTriggerPartialSwitch)
{
  for(const std::string xml : { R"(<SwitchControllers/>)", R"(<SwitchControllers activate="   "/>)",
                                R"(<SwitchControllers activate="{missing}" deactivate="old"/>)" })
  {
    auto bt = tree(xml);
    EXPECT_EQ(bt.tickExactlyOnce(), BT::NodeStatus::FAILURE) << xml;
  }
  EXPECT_TRUE(switcher->requests.empty());
}

TEST_F(SwitchControllersTest, RejectionAndFailureCanBeHandledByTheTree)
{
  auto bt = tree(R"(<Fallback>
    <SwitchControllers deactivate="old" message="{reason}"/>
    <AlwaysSuccess/>
  </Fallback>)");
  switcher->submission = { 0, robot_common::ControllerSwitchStatus::kFailed, "busy" };
  EXPECT_EQ(bt.tickExactlyOnce(), BT::NodeStatus::SUCCESS);
  EXPECT_EQ(bt.rootBlackboard()->get<std::string>("reason"), "busy");
  EXPECT_TRUE(switcher->polls.empty());
  switcher->submission = { 42, robot_common::ControllerSwitchStatus::kPending, {} };
  EXPECT_EQ(bt.tickExactlyOnce(), BT::NodeStatus::RUNNING);
  EXPECT_TRUE(bt.rootBlackboard()->get<std::string>("reason").empty());
  switcher->result = robot_common::ControllerSwitchResult{ 42, robot_common::ControllerSwitchStatus::kFailed,
                                                           "activation failed" };
  EXPECT_EQ(bt.tickExactlyOnce(), BT::NodeStatus::SUCCESS);
  EXPECT_EQ(bt.rootBlackboard()->get<std::string>("reason"), "activation failed");
  EXPECT_EQ(switcher->polls, std::vector<std::uint64_t>{ 42 });
}

TEST_F(SwitchControllersTest, MissingMismatchedAndReconnectedResultsFail)
{
  auto bt = tree(R"(<SwitchControllers activate="new"/>)");
  ASSERT_EQ(bt.tickExactlyOnce(), BT::NodeStatus::RUNNING);
  switcher->result.reset();
  EXPECT_EQ(bt.tickExactlyOnce(), BT::NodeStatus::FAILURE);
  ASSERT_EQ(bt.tickExactlyOnce(), BT::NodeStatus::RUNNING);
  switcher->result = robot_common::ControllerSwitchResult{ 18, robot_common::ControllerSwitchStatus::kSucceeded, {} };
  EXPECT_EQ(bt.tickExactlyOnce(), BT::NodeStatus::FAILURE);
  ASSERT_EQ(bt.tickExactlyOnce(), BT::NodeStatus::RUNNING);
  auto replacement = std::make_shared<Switcher>();
  replacement->result->status = robot_common::ControllerSwitchStatus::kSucceeded;
  resources.connect_controller_switcher(replacement);
  EXPECT_EQ(bt.tickExactlyOnce(), BT::NodeStatus::FAILURE);
  EXPECT_TRUE(replacement->polls.empty());
  resources.connect_controller_switcher(nullptr);
  EXPECT_EQ(bt.tickExactlyOnce(), BT::NodeStatus::FAILURE);
}

TEST_F(SwitchControllersTest, HaltDoesNotSubmitAnInverseRequestAndRestartReadsNewInputs)
{
  auto bt = tree(R"(<SwitchControllers activate="{start}"/>)");
  bt.rootBlackboard()->set("start", std::vector<std::string>{ "old" });
  ASSERT_EQ(bt.tickExactlyOnce(), BT::NodeStatus::RUNNING);
  bt.haltTree();
  EXPECT_EQ(switcher->requests.size(), 1u);
  EXPECT_TRUE(switcher->polls.empty());
  bt.rootBlackboard()->set("start", std::vector<std::string>{ "new" });
  switcher->submission.request_id = 19;
  ASSERT_EQ(bt.tickExactlyOnce(), BT::NodeStatus::RUNNING);
  ASSERT_EQ(switcher->requests.size(), 2u);
  EXPECT_EQ(switcher->requests.back().activate, std::vector<std::string>{ "new" });
  switcher->result = robot_common::ControllerSwitchResult{ 19, robot_common::ControllerSwitchStatus::kSucceeded, {} };
  EXPECT_EQ(bt.tickExactlyOnce(), BT::NodeStatus::SUCCESS);
  EXPECT_EQ(switcher->polls, std::vector<std::uint64_t>{ 19 });
}

TEST_F(SwitchControllersTest, TimeoutStopsWaitingWithoutResubmitting)
{
  auto bt = tree(R"(<Timeout msec="20"><SwitchControllers activate="new"/></Timeout>)");
  ASSERT_EQ(bt.tickExactlyOnce(), BT::NodeStatus::RUNNING);
  const auto deadline = std::chrono::steady_clock::now() + std::chrono::seconds(1);
  BT::NodeStatus status = BT::NodeStatus::RUNNING;
  while(status == BT::NodeStatus::RUNNING && std::chrono::steady_clock::now() < deadline)
  {
    std::this_thread::sleep_for(std::chrono::milliseconds(5));
    status = bt.tickExactlyOnce();
  }
  EXPECT_EQ(status, BT::NodeStatus::FAILURE);
  EXPECT_EQ(switcher->requests.size(), 1u);
}
}  // namespace
