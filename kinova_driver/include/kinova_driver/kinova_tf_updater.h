/*
 * kinova_tf_updater.h — ROS 2
 */

#ifndef KINOVA_DRIVER_KINOVA_TF_UPDATER_H
#define KINOVA_DRIVER_KINOVA_TF_UPDATER_H

#include <memory>
#include <rclcpp/rclcpp.hpp>
#include <kinova_msgs/msg/joint_angles.hpp>
#include <kinova_driver/kinova_arm_kinematics.h>

namespace kinova
{

class KinovaTFTree
{
 public:
  explicit KinovaTFTree(const std::shared_ptr<rclcpp::Node>& node, std::string& kinova_robotType);

 private:
  void jointAnglesMsgHandler(const kinova_msgs::msg::JointAngles::SharedPtr joint_angles);
  void calculatePostion(void);
  void tfUpdateHandler();

  std::shared_ptr<rclcpp::Node> node_;
  kinova::KinovaKinematics kinematics_;
  kinova_msgs::msg::JointAngles current_angles_;
  rclcpp::Time last_angle_update_;
  rclcpp::Subscription<kinova_msgs::msg::JointAngles>::SharedPtr joint_angles_subscriber_;
  rclcpp::TimerBase::SharedPtr tf_update_timer_;
};

}  // namespace kinova
#endif  // KINOVA_DRIVER_KINOVA_TF_UPDATER_H
