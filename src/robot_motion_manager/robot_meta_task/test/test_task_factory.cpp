#include <robot_meta_task/task_factory.hpp>

#include <gtest/gtest.h>

#include <stdexcept>

namespace
{
TEST(TaskFactory, RejectsInvalidRegistrationsAndKeepsTheFirstCreator)
{
  robot_meta_task::TaskFactory factory;
  robot_meta_task::TaskResources resources;
  bool called = false;
  const auto creator = [&](const nlohmann::json&, robot_meta_task::TaskResources&) {
    called = true;
    return std::unique_ptr<robot_meta_task::TaskRunner>{};
  };
  EXPECT_THROW(factory.register_task("", creator), std::invalid_argument);
  EXPECT_THROW(factory.register_task("  ", creator), std::invalid_argument);
  EXPECT_THROW(factory.register_task("test", {}), std::invalid_argument);
  EXPECT_FALSE(factory.has_task("test"));
  EXPECT_THROW(factory.create("test", "", resources), std::invalid_argument);
  factory.register_task("test", creator);
  EXPECT_TRUE(factory.has_task("test"));
  EXPECT_THROW(factory.register_task("test",
                                     [](const auto&, auto&) { return std::unique_ptr<robot_meta_task::TaskRunner>{}; }),
               std::invalid_argument);
  EXPECT_THROW(factory.create("test", "", resources), std::runtime_error);
  EXPECT_TRUE(called);
}

TEST(TaskFactory, ValidatesJsonBeforeCallingCreatorAndForwardsResources)
{
  robot_meta_task::TaskFactory factory;
  robot_meta_task::TaskResources resources;
  std::vector<nlohmann::json> inputs;
  factory.register_task("test", [&](const nlohmann::json& input, robot_meta_task::TaskResources& task) {
    EXPECT_EQ(&resources, &task);
    inputs.push_back(input);
    return std::unique_ptr<robot_meta_task::TaskRunner>{};
  });
  for(const auto* malformed : { "{", "[]", "null", "123", "true", "{}{}" })
  {
    EXPECT_THROW(factory.create("test", malformed, resources), std::invalid_argument);
  }
  EXPECT_TRUE(inputs.empty());
  EXPECT_THROW(factory.create("test", "", resources), std::runtime_error);
  EXPECT_THROW(factory.create("test", R"({"target":{"xyz":[1,2,3]}})", resources), std::runtime_error);
  ASSERT_EQ(inputs.size(), 2u);
  EXPECT_EQ(inputs.front(), nlohmann::json::object());
  EXPECT_EQ(inputs.back().at("target").at("xyz").at(2), 3);
}
}  // namespace
