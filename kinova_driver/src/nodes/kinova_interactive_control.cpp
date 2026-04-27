#include <memory>
#include <sstream>
#include <thread>

#include <rclcpp/rclcpp.hpp>
#include <tf2_geometry_msgs/tf2_geometry_msgs.hpp>
#include <rclcpp_action/rclcpp_action.hpp>
#include <interactive_markers/interactive_marker_server.hpp>
#include <tf2/LinearMath/Quaternion.h>
#include <tf2/LinearMath/Matrix3x3.h>

#include <visualization_msgs/msg/interactive_marker.hpp>
#include <geometry_msgs/msg/point.hpp>

#include <kinova/KinovaTypes.h>
#include "kinova_driver/kinova_ros_types.h"

#include <kinova_msgs/action/arm_joint_angles.hpp>
#include <kinova_msgs/action/arm_pose.hpp>
#include <kinova_msgs/action/set_fingers_position.hpp>
#include <kinova_msgs/msg/joint_angles.hpp>
#include <kinova_msgs/msg/kinova_pose.hpp>

using visualization_msgs::msg::InteractiveMarker;
using visualization_msgs::msg::InteractiveMarkerControl;
using visualization_msgs::msg::Marker;

std::shared_ptr<interactive_markers::InteractiveMarkerServer> armPose_interMark_server;
std::shared_ptr<interactive_markers::InteractiveMarkerServer> armJoint_interMark_server;

std::shared_ptr<rclcpp::Node> g_node;

kinova::KinovaAngles current_joint_command;
kinova::KinovaPose current_pose_command;

std::string tf_prefix_;
std::string kinova_robotType_;
int arm_joint_number_;

bool mouse_was_up = true;
bool getCurrentCommand = false;

void sendArmPoseGoal(geometry_msgs::msg::PoseStamped& endeffector_pose);
void sendArmJointGoal(const std::string& marker_name, double joint_offset);
void processFeedback(const visualization_msgs::msg::InteractiveMarkerFeedback::ConstSharedPtr& feedback);

Marker makeBox(InteractiveMarker& msg)
{
  Marker marker;
  marker.type = Marker::CUBE;
  marker.scale.x = msg.scale * 0.25f;
  marker.scale.y = msg.scale * 0.25f;
  marker.scale.z = msg.scale * 0.25f;
  marker.color.r = 0.5f;
  marker.color.g = 0.5f;
  marker.color.b = 0.5f;
  marker.color.a = 1.0f;
  return marker;
}

InteractiveMarkerControl& makeBoxControl(InteractiveMarker& msg)
{
  InteractiveMarkerControl control;
  control.always_visible = true;
  control.markers.push_back(makeBox(msg));
  msg.controls.push_back(control);
  return msg.controls.back();
}

void make1DofMarker(
  const std::string& frame_id, const std::string& axis, uint8_t interaction_mode,
  const geometry_msgs::msg::Point& position, const std::string& description, const std::string& name)
{
  InteractiveMarker int_marker;
  int_marker.header.frame_id = frame_id;
  int_marker.pose.position = position;
  int_marker.scale = 0.08f;
  int_marker.name = name;
  int_marker.description = description;

  makeBoxControl(int_marker);
  InteractiveMarkerControl control;

  if (interaction_mode == InteractiveMarkerControl::ROTATE_AXIS) {
    control.name = "rotate";
  } else if (interaction_mode == InteractiveMarkerControl::MOVE_AXIS) {
    control.name = "move";
  } else {
    RCLCPP_INFO(g_node->get_logger(), "interactive mode should be ROTATE_AXIS or MOVE_AXIS");
  }

  if (axis == "x") {
    control.orientation.w = 1;
    control.orientation.x = 1;
    control.orientation.y = 0;
    control.orientation.z = 0;
    control.name += "_x";
  } else if (axis == "y") {
    control.orientation.w = 1;
    control.orientation.x = 0;
    control.orientation.y = 0;
    control.orientation.z = 1;
    control.name += "_y";
  } else if (axis == "z") {
    control.orientation.w = 1;
    control.orientation.x = 0;
    control.orientation.y = 1;
    control.orientation.z = 0;
    control.name += "_z";
  } else {
    RCLCPP_INFO(g_node->get_logger(), "The rotation axis must be x, y or z.");
  }

  control.interaction_mode = interaction_mode;
  int_marker.controls.push_back(control);

  armJoint_interMark_server->insert(int_marker);
  armJoint_interMark_server->setCallback(int_marker.name, &processFeedback);
}

void make6DofMarker(
  bool fixed, uint8_t interaction_mode,
  const geometry_msgs::msg::Pose& pose, bool show_6dof)
{
  InteractiveMarker int_marker;
  int_marker.header.frame_id = tf_prefix_ + "_link_base";
  int_marker.pose = pose;
  int_marker.scale = 0.1f;
  int_marker.name = "cartesian_6dof";
  int_marker.description = "6-DOF Cartesian Control";

  makeBoxControl(int_marker);
  int_marker.controls[0].interaction_mode = interaction_mode;

  InteractiveMarkerControl control;

  if (fixed) {
    int_marker.name += "_fixed";
    int_marker.description += "\n(fixed orientation)";
    control.orientation_mode = InteractiveMarkerControl::FIXED;
  }

  if (show_6dof) {
    control.orientation.w = 1;
    control.orientation.x = 1;
    control.orientation.y = 0;
    control.orientation.z = 0;
    control.name = "rotate_x";
    control.interaction_mode = InteractiveMarkerControl::ROTATE_AXIS;
    int_marker.controls.push_back(control);
    control.name = "move_x";
    control.interaction_mode = InteractiveMarkerControl::MOVE_AXIS;
    int_marker.controls.push_back(control);

    control.orientation.w = 1;
    control.orientation.x = 0;
    control.orientation.y = 1;
    control.orientation.z = 0;
    control.name = "rotate_y";
    control.interaction_mode = InteractiveMarkerControl::ROTATE_AXIS;
    int_marker.controls.push_back(control);
    control.name = "move_y";
    control.interaction_mode = InteractiveMarkerControl::MOVE_AXIS;
    int_marker.controls.push_back(control);

    control.orientation.w = 1;
    control.orientation.x = 0;
    control.orientation.y = 0;
    control.orientation.z = 1;
    control.name = "rotate_z";
    control.interaction_mode = InteractiveMarkerControl::ROTATE_AXIS;
    int_marker.controls.push_back(control);
    control.name = "move_z";
    control.interaction_mode = InteractiveMarkerControl::MOVE_AXIS;
    int_marker.controls.push_back(control);
  }

  armPose_interMark_server->insert(int_marker);
  armPose_interMark_server->setCallback(int_marker.name, &processFeedback);
}

void sendArmPoseGoal(geometry_msgs::msg::PoseStamped& endeffector_pose)
{
  using ArmPose = kinova_msgs::action::ArmPose;
  auto client = rclcpp_action::create_client<ArmPose>(g_node, "/" + tf_prefix_ + "_driver/pose_action/tool_pose");
  if (!client->wait_for_action_server(std::chrono::seconds(5))) {
    RCLCPP_ERROR(g_node->get_logger(), "Arm pose action not available");
    return;
  }
  ArmPose::Goal goal;
  goal.pose = endeffector_pose;
  RCLCPP_INFO(
    g_node->get_logger(), "Sending arm pose goal (frame %s)", goal.pose.header.frame_id.c_str());
  client->async_send_goal(goal);
}

void sendArmJointGoal(const std::string& marker_name, double joint_offset)
{
  using ArmJointAngles = kinova_msgs::action::ArmJointAngles;
  auto client = rclcpp_action::create_client<ArmJointAngles>(
    g_node, "/" + tf_prefix_ + "_driver/joints_action/joint_angles");
  if (!client->wait_for_action_server(std::chrono::seconds(5))) {
    RCLCPP_ERROR(g_node->get_logger(), "Joint angles action not available");
    return;
  }

  ArmJointAngles::Goal goal;
  goal.angles.joint1 = current_joint_command.Actuator1;
  goal.angles.joint2 = current_joint_command.Actuator2;
  goal.angles.joint3 = current_joint_command.Actuator3;
  goal.angles.joint4 = current_joint_command.Actuator4;
  if (arm_joint_number_ == 4) {
    goal.angles.joint5 = 0.0;
    goal.angles.joint6 = 0.0;
  } else if (arm_joint_number_ == 6) {
    goal.angles.joint5 = current_joint_command.Actuator5;
    goal.angles.joint6 = current_joint_command.Actuator6;
  }

  char idx = *marker_name.rbegin() - '0';
  switch (idx) {
    case 1:
      goal.angles.joint1 += joint_offset;
      break;
    case 2:
      goal.angles.joint2 += joint_offset;
      break;
    case 3:
      goal.angles.joint3 += joint_offset;
      break;
    case 4:
      goal.angles.joint4 += joint_offset;
      break;
    case 5:
      if (arm_joint_number_ == 6) {
        goal.angles.joint5 += joint_offset;
      }
      break;
    case 6:
      if (arm_joint_number_ == 6) {
        goal.angles.joint6 += joint_offset;
      }
      break;
    default:
      break;
  }

  RCLCPP_INFO(
    g_node->get_logger(), "Joint goal (deg): %f %f %f %f %f %f", goal.angles.joint1, goal.angles.joint2,
    goal.angles.joint3, goal.angles.joint4, goal.angles.joint5, goal.angles.joint6);
  client->async_send_goal(goal);
}

void processFeedback(const visualization_msgs::msg::InteractiveMarkerFeedback::ConstSharedPtr& feedback)
{
  tf2::Quaternion quaternion_mousedown, quaternion_mouseup;
  double roll_mousedown = 0, pitch_mousedown = 0, yaw_mousedown = 0;
  double roll_mouseup = 0, pitch_mouseup = 0, yaw_mouseup = 0;

  switch (feedback->event_type) {
    case visualization_msgs::msg::InteractiveMarkerFeedback::BUTTON_CLICK:
      break;
    case visualization_msgs::msg::InteractiveMarkerFeedback::POSE_UPDATE:
      break;
    case visualization_msgs::msg::InteractiveMarkerFeedback::MOUSE_DOWN:
      if (mouse_was_up) {
        tf2::fromMsg(feedback->pose.orientation, quaternion_mousedown);
        tf2::Matrix3x3(quaternion_mousedown).getRPY(roll_mousedown, pitch_mousedown, yaw_mousedown);
      }
      mouse_was_up = false;
      break;
    case visualization_msgs::msg::InteractiveMarkerFeedback::MOUSE_UP:
      tf2::fromMsg(feedback->pose.orientation, quaternion_mouseup);
      tf2::Matrix3x3(quaternion_mouseup).getRPY(roll_mouseup, pitch_mouseup, yaw_mouseup);
      if (feedback->marker_name == "cartesian_6dof") {
        geometry_msgs::msg::PoseStamped pose_endeffector;
        pose_endeffector.header.frame_id = tf_prefix_ + "_link_base";
        pose_endeffector.header.stamp = g_node->now();
        pose_endeffector.pose = feedback->pose;
        sendArmPoseGoal(pose_endeffector);
      } else {
        sendArmJointGoal(feedback->marker_name, (yaw_mouseup - yaw_mousedown) * 180.0 / M_PI);
      }
      mouse_was_up = true;
      break;
    default:
      break;
  }
}

void currentJointsFeedback(const kinova_msgs::msg::JointAngles::SharedPtr joint_command)
{
  current_joint_command.Actuator1 = joint_command->joint1;
  current_joint_command.Actuator2 = joint_command->joint2;
  current_joint_command.Actuator3 = joint_command->joint3;
  current_joint_command.Actuator4 = joint_command->joint4;
  current_joint_command.Actuator5 = joint_command->joint5;
  current_joint_command.Actuator6 = joint_command->joint6;
}

void currentPoseFeedback(const kinova_msgs::msg::KinovaPose::SharedPtr pose_command)
{
  current_pose_command.X = pose_command->x;
  current_pose_command.Y = pose_command->y;
  current_pose_command.Z = pose_command->z;
  current_pose_command.ThetaX = pose_command->theta_x;
  current_pose_command.ThetaY = pose_command->theta_y;
  current_pose_command.ThetaZ = pose_command->theta_z;

  if (!getCurrentCommand) {
    geometry_msgs::msg::Pose pose;
    pose.position.x = current_pose_command.X;
    pose.position.y = current_pose_command.Y;
    pose.position.z = current_pose_command.Z;
    tf2::Quaternion q = kinova::EulerXYZ2Quaternion(
      current_pose_command.ThetaX, current_pose_command.ThetaY, current_pose_command.ThetaZ);
    tf2::convert(q, pose.orientation);
    make6DofMarker(false, InteractiveMarkerControl::NONE, pose, true);
    armPose_interMark_server->applyChanges();
    getCurrentCommand = true;
  }
}

int main(int argc, char** argv)
{
  rclcpp::init(argc, argv);
  g_node = std::make_shared<rclcpp::Node>(
    "kinova_interactive_control",
    rclcpp::NodeOptions().automatically_declare_parameters_from_overrides(true));

  if ((argc <= 1) || (argv[argc - 1] == NULL)) {
    std::cerr << "No kinova_robotType provided in the argument!" << std::endl;
    return -1;
  }
  kinova_robotType_ = argv[argc - 1];
  RCLCPP_INFO(g_node->get_logger(), "kinova_robotType is %s.", kinova_robotType_.c_str());

  tf_prefix_ = kinova_robotType_;
  arm_joint_number_ = kinova_robotType_[3] - '0';

  auto sub_j = g_node->create_subscription<kinova_msgs::msg::JointAngles>(
    "/" + tf_prefix_ + "_driver/out/joint_command", 1, currentJointsFeedback);
  auto sub_p = g_node->create_subscription<kinova_msgs::msg::KinovaPose>(
    "/" + tf_prefix_ + "_driver/out/cartesian_command", 1, currentPoseFeedback);
  (void)sub_j;
  (void)sub_p;

  armJoint_interMark_server = std::make_shared<interactive_markers::InteractiveMarkerServer>(
    tf_prefix_ + "_interactive_control_Joint", g_node);
  armPose_interMark_server = std::make_shared<interactive_markers::InteractiveMarkerServer>(
    tf_prefix_ + "_interactive_control_Cart", g_node);

  std::this_thread::sleep_for(std::chrono::milliseconds(100));

  geometry_msgs::msg::Point zero;
  zero.x = zero.y = zero.z = 0;
  make1DofMarker(tf_prefix_ + "_link_1", "z", InteractiveMarkerControl::ROTATE_AXIS, zero, "1st Axis", "marker_joint1");
  make1DofMarker(tf_prefix_ + "_link_2", "z", InteractiveMarkerControl::ROTATE_AXIS, zero, "2nd Axis", "marker_joint2");
  make1DofMarker(tf_prefix_ + "_link_3", "z", InteractiveMarkerControl::ROTATE_AXIS, zero, "3rd Axis", "marker_joint3");
  make1DofMarker(tf_prefix_ + "_link_4", "z", InteractiveMarkerControl::ROTATE_AXIS, zero, "4th Axis", "marker_joint4");
  if (arm_joint_number_ == 6) {
    make1DofMarker(
      tf_prefix_ + "_link_5", "z", InteractiveMarkerControl::ROTATE_AXIS, zero, "5th Axis", "marker_joint5");
    make1DofMarker(
      tf_prefix_ + "_link_6", "z", InteractiveMarkerControl::ROTATE_AXIS, zero, "6th Axis", "marker_joint6");
  }

  armJoint_interMark_server->applyChanges();
  armPose_interMark_server->applyChanges();

  rclcpp::spin(g_node);
  armJoint_interMark_server.reset();
  armPose_interMark_server.reset();
  return 0;
}
