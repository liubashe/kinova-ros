#ifndef KINOVA_DRIVER_KINOVA_ANGLES_ACTION_H
#define KINOVA_DRIVER_KINOVA_ANGLES_ACTION_H

#include <memory>
#include <thread>
#include <rclcpp/rclcpp.hpp>
#include <rclcpp_action/rclcpp_action.hpp>
#include <kinova_msgs/action/arm_joint_angles.hpp>
#include "kinova_driver/kinova_comm.h"

namespace kinova
{

class KinovaAnglesActionServer
{
 public:
    using ArmJointAngles = kinova_msgs::action::ArmJointAngles;
    using GoalHandle = rclcpp_action::ServerGoalHandle<ArmJointAngles>;

    KinovaAnglesActionServer(KinovaComm &, const std::shared_ptr<rclcpp::Node>& node);
    ~KinovaAnglesActionServer();

 private:
    rclcpp_action::GoalResponse handle_goal(
        const rclcpp_action::GoalUUID & uuid,
        std::shared_ptr<const ArmJointAngles::Goal> goal);
    rclcpp_action::CancelResponse handle_cancel(const std::shared_ptr<GoalHandle> goal_handle);
    void handle_accepted(const std::shared_ptr<GoalHandle> goal_handle);
    void execute(const std::shared_ptr<GoalHandle> goal_handle);

    std::shared_ptr<rclcpp::Node> node_;
    std::shared_ptr<rclcpp::Node> parent_node_;
    rclcpp::Logger logger_;
    KinovaComm &arm_comm_;
    rclcpp_action::Server<ArmJointAngles>::SharedPtr action_server_;

    rclcpp::Time last_nonstall_time_;
    KinovaAngles last_nonstall_angles_;

    double stall_interval_seconds_;
    double stall_threshold_;
    double rate_hz_;
    float tolerance_;
    double jointSpeedLimitJoints123;
    double jointSpeedLimitJoints456;
};

}  // namespace kinova
#endif
