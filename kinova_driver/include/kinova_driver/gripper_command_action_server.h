#ifndef GRIPPER_COMMAND_ACTION_SERVER_H
#define GRIPPER_COMMAND_ACTION_SERVER_H

#include <memory>
#include <mutex>
#include <string>
#include <vector>

#include <rclcpp/rclcpp.hpp>
#include <rclcpp_action/rclcpp_action.hpp>
#include <control_msgs/action/gripper_command.hpp>
#include <kinova_msgs/action/set_fingers_position.hpp>
#include <kinova_msgs/msg/finger_position.hpp>

namespace kinova
{

class GripperCommandActionController
{
  using GripperCommand = control_msgs::action::GripperCommand;
  using SetFingersPosition = kinova_msgs::action::SetFingersPosition;
  using GoalHandleGC = rclcpp_action::ServerGoalHandle<GripperCommand>;

 public:
  GripperCommandActionController(const rclcpp::Node::SharedPtr& node, std::string& robot_name);
  ~GripperCommandActionController();

 private:
  rclcpp::Node::SharedPtr node_;
  rclcpp_action::Server<GripperCommand>::SharedPtr action_server_gripper_command_;
  rclcpp_action::Client<SetFingersPosition>::SharedPtr action_client_set_finger_;

  rclcpp::Subscription<kinova_msgs::msg::FingerPosition>::SharedPtr sub_fingers_state_;

  std::mutex goal_mutex_;
  bool has_active_goal_;
  std::shared_ptr<GoalHandleGC> active_goal_;
  kinova_msgs::msg::FingerPosition::SharedPtr last_finger_state_;

  std::vector<std::string> gripper_joint_names_;
  double gripper_command_goal_constraint_;
  int gripper_joint_num_;

  double finger_max_turn_;
  double finger_conv_ratio_;

  rclcpp_action::GoalResponse handle_goal(
    const rclcpp_action::GoalUUID& uuid,
    std::shared_ptr<const GripperCommand::Goal> goal);
  rclcpp_action::CancelResponse handle_cancel(const std::shared_ptr<GoalHandleGC> goal_handle);
  void handle_accepted(const std::shared_ptr<GoalHandleGC> goal_handle);

  void controllerStateCB(const kinova_msgs::msg::FingerPosition::SharedPtr msg);
};

}  // namespace kinova

#endif  // GRIPPER_COMMAND_ACTION_SERVER_H
