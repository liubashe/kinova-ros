#ifndef KINOVA_JOINT_TRAJECTORY_CONTROLLER_H
#define KINOVA_JOINT_TRAJECTORY_CONTROLLER_H

#include <memory>
#include <string>
#include <vector>
#include <boost/thread.hpp>
#include <boost/thread/mutex.hpp>
#include <rclcpp/rclcpp.hpp>
#include <trajectory_msgs/msg/joint_trajectory.hpp>
#include <control_msgs/msg/joint_trajectory_controller_state.hpp>
#include <sensor_msgs/msg/joint_state.hpp>
#include <kinova_msgs/msg/joint_velocity.hpp>

#include "kinova_driver/kinova_ros_types.h"
#include "kinova_driver/kinova_comm.h"
#include "kinova_driver/kinova_api.h"

namespace kinova
{

class JointTrajectoryController
{
public:
    JointTrajectoryController(kinova::KinovaComm &kinova_comm, const std::shared_ptr<rclcpp::Node>& n);
    ~JointTrajectoryController();

private:
    std::shared_ptr<rclcpp::Node> nh_;

    rclcpp::Subscription<trajectory_msgs::msg::JointTrajectory>::SharedPtr sub_command_;
    rclcpp::Publisher<control_msgs::msg::JointTrajectoryControllerState>::SharedPtr pub_joint_feedback_;
    rclcpp::Publisher<kinova_msgs::msg::JointVelocity>::SharedPtr pub_joint_velocity_;

    rclcpp::Time previous_pub_;
    rclcpp::Time time_pub_joint_vel_;

    rclcpp::TimerBase::SharedPtr timer_pub_joint_vel_;
    boost::mutex terminate_thread_mutex_;
    boost::thread* thread_update_state_;
    bool terminate_thread_;

    KinovaComm & kinova_comm_;

    std::vector<trajectory_msgs::msg::JointTrajectoryPoint> traj_command_points_;
    control_msgs::msg::JointTrajectoryControllerState traj_feedback_msg_;

    std::vector<KinovaAngles> kinova_angle_command_;

    uint number_joint_;
    int traj_command_points_index_;
    std::vector<std::string> joint_names_;
    std::string prefix_;
    std::string traj_frame_id_;

    void commandCB(const trajectory_msgs::msg::JointTrajectory::SharedPtr traj_msg);
    void update_state();
    void pub_joint_vel();
};

}

#endif
