#ifndef JOINT_TRAJECTORY_ACTION_SERVER_H
#define JOINT_TRAJECTORY_ACTION_SERVER_H

#include <map>
#include <memory>
#include <mutex>
#include <string>
#include <vector>

#include <rclcpp/rclcpp.hpp>
#include <rclcpp_action/rclcpp_action.hpp>
#include <control_msgs/action/follow_joint_trajectory.hpp>
#include <control_msgs/msg/joint_trajectory_controller_state.hpp>
#include <trajectory_msgs/msg/joint_trajectory.hpp>

namespace kinova
{

class JointTrajectoryActionController
{
  using FollowJointTrajectory = control_msgs::action::FollowJointTrajectory;
  using GoalHandleFJT = rclcpp_action::ServerGoalHandle<FollowJointTrajectory>;

 public:
  JointTrajectoryActionController(const rclcpp::Node::SharedPtr& node, std::string& robot_name);
  ~JointTrajectoryActionController();

 private:
  rclcpp::Node::SharedPtr node_;
  rclcpp_action::Server<FollowJointTrajectory>::SharedPtr action_server_;

  rclcpp::Publisher<trajectory_msgs::msg::JointTrajectory>::SharedPtr pub_controller_command_;
  rclcpp::Subscription<control_msgs::msg::JointTrajectoryControllerState>::SharedPtr sub_controller_state_;
  rclcpp::TimerBase::SharedPtr watchdog_timer_;

  std::mutex goal_mutex_;
  std::shared_ptr<GoalHandleFJT> active_goal_;
  bool has_active_goal_;
  bool first_fb_;
  rclcpp::Time start_time_;
  trajectory_msgs::msg::JointTrajectory current_traj_;
  control_msgs::msg::JointTrajectoryControllerState::SharedPtr last_controller_state_;

  std::vector<std::string> joint_names_;
  std::map<std::string, double> goal_constraints_;
  std::map<std::string, double> trajectory_constraints_;
  double goal_time_constraint_;
  double stopped_velocity_tolerance_;

  rclcpp_action::GoalResponse handle_goal(
    const rclcpp_action::GoalUUID& uuid,
    std::shared_ptr<const FollowJointTrajectory::Goal> goal);
  rclcpp_action::CancelResponse handle_cancel(const std::shared_ptr<GoalHandleFJT> goal_handle);
  void handle_accepted(const std::shared_ptr<GoalHandleFJT> goal_handle);

  void controllerStateCB(const control_msgs::msg::JointTrajectoryControllerState::SharedPtr msg);
  void watchdog();
};

}  // namespace kinova

#endif  // JOINT_TRAJECTORY_ACTION_SERVER_H
