/*
 * kinova_arm_kinematics.h — ROS 2 (tf2)
 */

#ifndef KINOVA_DRIVER_KINOVA_ARM_KINEMATICS_H
#define KINOVA_DRIVER_KINOVA_ARM_KINEMATICS_H

#include <math.h>

#include <memory>
#include <rclcpp/rclcpp.hpp>
#include <tf2_ros/transform_broadcaster.h>
#include <geometry_msgs/msg/transform_stamped.hpp>

#include <string>
#include <vector>

#include <tf2/LinearMath/Matrix3x3.h>
#include <tf2/LinearMath/Quaternion.h>
#include <tf2/LinearMath/Vector3.h>

namespace kinova
{

class KinovaKinematics
{
 public:
  explicit KinovaKinematics(const std::shared_ptr<rclcpp::Node>& node, std::string& kinova_robotType);

  void updateForward(float* Q);

  inline float degToRad(float degrees)
  {
    return (degrees * (M_PI / 180));
  }

 private:
  geometry_msgs::msg::Transform DHParam2Transform(float d, float theta, float a, float alpha);

  std::shared_ptr<rclcpp::Node> node_;
  std::unique_ptr<tf2_ros::TransformBroadcaster> broadcaster_;

  std::string kinova_robotType_;
  std::string tf_prefix_;

  char robot_category_;
  int robot_category_version_;
  char wrist_type_;
  int arm_joint_number_;
  char robot_mode_;
  int finger_number_;
  int joint_total_number_;

  std::string baseFrame;

  double D1_;
  double D2_;
  double D3_;
  double D4_;
  double D5_;
  double D6_;
  double D7_;
  double e2_;
  double wrist_deg_;

  std::vector<double> DH_a_;
  std::vector<double> DH_d_;
  std::vector<double> DH_alpha_;
  std::vector<double> DH_theta_sign_;
  std::vector<double> DH_theta_offset_;
};

}  // namespace kinova
#endif  // KINOVA_DRIVER_KINOVA_ARM_KINEMATICS_H
