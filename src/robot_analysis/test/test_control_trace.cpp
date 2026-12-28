#include <gtest/gtest.h>
#include <robot_analysis/control_trace.hpp>
#include <filesystem>
#include <fstream>
#include <sstream>

TEST(ControlTrace, PairsASuccessfulWriteWithOnlyItsNextRead)
{
  const std::string xml = R"(<robot name="probe"><ros2_control name="probe" type="system">
    <hardware><plugin>robot_motion_mock/MockSystem</plugin></hardware>
    <joint name="axis">
      <command_interface name="position"><param name="max">1</param></command_interface>
      <state_interface name="position"/>
    </joint>
    </ros2_control></robot>)";
  hardware_interface::ResourceManager hardware(xml, true, true);
  auto trace = robot_analysis::ControlTrace::open(hardware);
  ASSERT_TRUE(trace);
  const std::filesystem::path path = trace->path();
  auto command = hardware.claim_command_interface("axis/position");
  const rclcpp::Time now(0);
  const auto dt = rclcpp::Duration::from_seconds(0.002);
  trace->after_read(true);  // First read has no preceding write.
  command.set_value(2);
  trace->before_write();
  ASSERT_TRUE(hardware.write(now, dt).ok);
  command.set_value(0.5);  // Command storage is mutable. Preserve the earlier value.
  ASSERT_TRUE(hardware.read(now, dt).ok);
  trace->after_read(true);
  trace->before_write();
  trace->after_read(false);  // Failed read.
  trace->after_read(true);
  trace->before_write();
  trace->discard_command();  // Failed write or loop restart.
  trace->after_read(true);
  trace.reset();

  std::ifstream input(path);
  std::string line;
  ASSERT_TRUE(std::getline(input, line));
  EXPECT_EQ(line, "cmd_cycle,cmd_ns,state_ns,\"cmd/axis/position\",\"state/axis/position\"");
  ASSERT_TRUE(std::getline(input, line));
  std::istringstream values(line);
  std::vector<std::string> fields;
  while (std::getline(values, line, ',')) fields.push_back(line);
  ASSERT_EQ(fields.size(), 5u);
  EXPECT_EQ(fields[0], "1");
  EXPECT_LE(std::stoll(fields[1]), std::stoll(fields[2]));
  EXPECT_EQ(fields[3], "2");
  EXPECT_EQ(fields[4], "1");
  ASSERT_TRUE(std::getline(input, line));
  EXPECT_EQ(line, "# dropped_pairs=0");
  EXPECT_FALSE(std::getline(input, line));
  std::filesystem::remove(path);
  std::filesystem::remove(path.parent_path());
}
