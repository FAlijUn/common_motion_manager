#include "hardware_interface/resource_manager.hpp"

#include <gtest/gtest.h>

#include <atomic>
#include <stdexcept>
#include <thread>

namespace
{
void register_reference(hardware_interface::ResourceManager& manager, const std::string& name, double& value)
{
  std::vector<hardware_interface::CommandInterface> interfaces;
  interfaces.emplace_back(name, "position", &value);
  manager.import_controller_reference_interfaces(name, interfaces);
  manager.make_controller_reference_interfaces_available(name);
}

TEST(ResourceManagerLocking, KeepsClaimedReferencesAliveUntilRelease)
{
  double q = 0.0;
  double dq = 0.0;
  hardware_interface::ResourceManager manager;
  std::vector<hardware_interface::CommandInterface> interfaces;
  interfaces.emplace_back("arm", "position", &q);
  interfaces.emplace_back("arm", "velocity", &dq);
  manager.import_controller_reference_interfaces("arm", interfaces);
  manager.make_controller_reference_interfaces_available("arm");
  {
    auto loan = manager.claim_command_interface("arm/velocity");
    EXPECT_TRUE(manager.command_interface_is_claimed("arm/velocity"));
    EXPECT_THROW(manager.claim_command_interface("arm/velocity"), std::runtime_error);
    EXPECT_FALSE(manager.try_make_controller_reference_interfaces_unavailable("arm"));
    EXPECT_TRUE(manager.command_interface_is_available("arm/position"));
    EXPECT_TRUE(manager.command_interface_is_available("arm/velocity"));
    manager.make_controller_reference_interfaces_unavailable("arm");
    EXPECT_THROW(manager.remove_controller_reference_interfaces("arm"), std::runtime_error);
    EXPECT_TRUE(manager.command_interface_exists("arm/position"));
    loan.set_value(1.5);
    EXPECT_DOUBLE_EQ(dq, 1.5);
  }
  manager.make_controller_reference_interfaces_available("arm");
  EXPECT_FALSE(manager.command_interface_is_claimed("arm/velocity"));
  ASSERT_TRUE(manager.try_make_controller_reference_interfaces_unavailable("arm"));
  EXPECT_FALSE(manager.command_interface_is_available("arm/position"));
  EXPECT_FALSE(manager.command_interface_is_available("arm/velocity"));
  EXPECT_TRUE(manager.command_interface_exists("arm/position"));
  EXPECT_THROW(manager.claim_command_interface("arm/position"), std::runtime_error);
  manager.remove_controller_reference_interfaces("arm");
  EXPECT_FALSE(manager.command_interface_exists("arm/position"));
  EXPECT_FALSE(manager.command_interface_is_available("arm/velocity"));
  EXPECT_THROW(manager.claim_command_interface("arm/velocity"), std::runtime_error);
}

TEST(ResourceManagerLocking, ConcurrentClaimsAndRegistrationFinishWithoutLockInversion)
{
  double q = 0.0;
  double other = 0.0;
  hardware_interface::ResourceManager manager;
  register_reference(manager, "arm", q);
  std::atomic<bool> start{false};
  std::thread registration([&] {
    while (!start.load()) std::this_thread::yield();
    for (int i = 0; i < 1000; ++i)
    {
      register_reference(manager, "other", other);
      manager.remove_controller_reference_interfaces("other");
    }
  });
  start.store(true);
  for (int i = 0; i < 1000; ++i)
  {
    auto loan = manager.claim_command_interface("arm/position");
    EXPECT_TRUE(manager.command_interface_is_claimed("arm/position"));
    loan.set_value(i);
  }
  registration.join();
  EXPECT_DOUBLE_EQ(q, 999.0);
  EXPECT_FALSE(manager.command_interface_is_claimed("arm/position"));
  EXPECT_FALSE(manager.command_interface_is_available("other/position"));
}
}  // namespace
