#ifndef KINOVA_DRIVER_KINOVA_FINGERS_ACTION_H
#define KINOVA_DRIVER_KINOVA_FINGERS_ACTION_H

#include <memory>
#include <thread>
#include <rclcpp/rclcpp.hpp>
#include <rclcpp_action/rclcpp_action.hpp>
#include <kinova_msgs/action/set_fingers_position.hpp>
#include "kinova_driver/kinova_comm.h"

namespace kinova
{

class KinovaFingersActionServer
{
 public:
    using SetFingersPosition = kinova_msgs::action::SetFingersPosition;
    using GoalHandle = rclcpp_action::ServerGoalHandle<SetFingersPosition>;

    KinovaFingersActionServer(KinovaComm &, const std::shared_ptr<rclcpp::Node>& node);
    ~KinovaFingersActionServer();

 private:
    rclcpp_action::GoalResponse handle_goal(
        const rclcpp_action::GoalUUID & uuid,
        std::shared_ptr<const SetFingersPosition::Goal> goal);
    rclcpp_action::CancelResponse handle_cancel(const std::shared_ptr<GoalHandle> goal_handle);
    void handle_accepted(const std::shared_ptr<GoalHandle> goal_handle);
    void execute(const std::shared_ptr<GoalHandle> goal_handle);

    std::shared_ptr<rclcpp::Node> node_;
    rclcpp::Logger logger_;
    KinovaComm &arm_comm_;
    rclcpp_action::Server<SetFingersPosition>::SharedPtr action_server_;

    rclcpp::Time last_nonstall_time_;
    kinova::FingerAngles last_nonstall_finger_positions_;

    double stall_interval_seconds_;
    double stall_threshold_;
    double rate_hz_;
    float tolerance_;
};

}  // namespace kinova
#endif
