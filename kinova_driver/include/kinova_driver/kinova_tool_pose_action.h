#ifndef KINOVA_DRIVER_KINOVA_POSE_ACTION_H_s
#define KINOVA_DRIVER_KINOVA_POSE_ACTION_H_s

#include <memory>
#include <string>
#include <thread>
#include <rclcpp/rclcpp.hpp>
#include <rclcpp_action/rclcpp_action.hpp>
#include <tf2_ros/buffer.h>
#include <tf2_ros/transform_listener.h>
#include <kinova_msgs/action/arm_pose.hpp>
#include "kinova_driver/kinova_comm.h"

namespace kinova
{

class KinovaPoseActionServer
{
 public:
    using ArmPose = kinova_msgs::action::ArmPose;
    using GoalHandleArmPose = rclcpp_action::ServerGoalHandle<ArmPose>;

    KinovaPoseActionServer(KinovaComm &, const std::shared_ptr<rclcpp::Node>& node,
                           const std::string &kinova_robotType, const std::string &kinova_robotName);
    ~KinovaPoseActionServer();

 private:
    rclcpp_action::GoalResponse handle_goal(
        const rclcpp_action::GoalUUID & uuid,
        std::shared_ptr<const ArmPose::Goal> goal);
    rclcpp_action::CancelResponse handle_cancel(
        const std::shared_ptr<GoalHandleArmPose> goal_handle);
    void handle_accepted(const std::shared_ptr<GoalHandleArmPose> goal_handle);
    void execute(const std::shared_ptr<GoalHandleArmPose> goal_handle);

    std::shared_ptr<rclcpp::Node> node_;
    rclcpp::Logger logger_;
    std::string kinova_robotType_;
    std::string kinova_robotName_;
    KinovaComm &arm_comm_;
    rclcpp_action::Server<ArmPose>::SharedPtr action_server_;
    std::shared_ptr<tf2_ros::Buffer> tf_buffer_;
    std::shared_ptr<tf2_ros::TransformListener> tf_listener_;

    rclcpp::Time last_nonstall_time_;
    kinova::KinovaPose last_nonstall_pose_;

    std::string link_base_frame_;
    double stall_interval_seconds_;
    double stall_threshold_;
    double rate_hz_;
    float position_tolerance_;
    float EulerAngle_tolerance_;
    std::string tf_prefix_;
};

}  // namespace kinova
#endif
