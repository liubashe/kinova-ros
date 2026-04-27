#include <memory>
#include <thread>

#include <rclcpp/rclcpp.hpp>
#include <moveit/move_group_interface/move_group_interface.hpp>

int main(int argc, char **argv)
{
  rclcpp::init(argc, argv);
  auto node = std::make_shared<rclcpp::Node>(
    "motion_plan",
    rclcpp::NodeOptions().automatically_declare_parameters_from_overrides(true));

  rclcpp::executors::SingleThreadedExecutor executor;
  executor.add_node(node);
  std::thread spinner([&executor]() { executor.spin(); });

  static const char *kPlanningGroup = "arm";
  moveit::planning_interface::MoveGroupInterface move_group(node, kPlanningGroup);

  move_group.setNamedTarget("Home");
  moveit::planning_interface::MoveGroupInterface::Plan plan;
  bool ok = (move_group.plan(plan) == moveit::core::MoveItErrorCode::SUCCESS);
  RCLCPP_INFO(node->get_logger(), "Plan to named state 'Home': %s", ok ? "SUCCESS" : "FAILED");

  rclcpp::shutdown();
  spinner.join();
  return ok ? 0 : 1;
}
