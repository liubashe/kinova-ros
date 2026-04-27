#include <kinova_driver/kinova_tf_updater.h>
#include <kinova_driver/kinova_ros_types.h>

namespace kinova
{

KinovaTFTree::KinovaTFTree(const std::shared_ptr<rclcpp::Node>& node, std::string& kinova_robotType)
  : node_(node), kinematics_(node, kinova_robotType)
{
  joint_angles_subscriber_ = node_->create_subscription<kinova_msgs::msg::JointAngles>(
    "in/joint_angles", 1,
    std::bind(&KinovaTFTree::jointAnglesMsgHandler, this, std::placeholders::_1));
  current_angles_.joint1 = 0;
  current_angles_.joint2 = 0;
  current_angles_.joint3 = 0;
  current_angles_.joint4 = 0;
  current_angles_.joint5 = 0;
  current_angles_.joint6 = 0;
  current_angles_.joint7 = 0;
  last_angle_update_ = node_->now();
  tf_update_timer_ = node_->create_wall_timer(
    std::chrono::milliseconds(10),
    std::bind(&KinovaTFTree::tfUpdateHandler, this));
  tf_update_timer_->cancel();
}

void KinovaTFTree::jointAnglesMsgHandler(const kinova_msgs::msg::JointAngles::SharedPtr joint_angles)
{
  current_angles_.joint1 = joint_angles->joint1;
  current_angles_.joint2 = joint_angles->joint2;
  current_angles_.joint3 = joint_angles->joint3;
  current_angles_.joint4 = joint_angles->joint4;
  current_angles_.joint5 = joint_angles->joint5;
  current_angles_.joint6 = joint_angles->joint6;
  current_angles_.joint7 = joint_angles->joint7;
  last_angle_update_ = node_->now();
  tf_update_timer_->reset();
}

void KinovaTFTree::calculatePostion(void)
{
  float Q[7] = {kinematics_.degToRad(current_angles_.joint1),
                 kinematics_.degToRad(current_angles_.joint2),
                 kinematics_.degToRad(current_angles_.joint3),
                 kinematics_.degToRad(current_angles_.joint4),
                 kinematics_.degToRad(current_angles_.joint5),
                 kinematics_.degToRad(current_angles_.joint6),
                 kinematics_.degToRad(current_angles_.joint7)};

  kinematics_.updateForward(Q);
}

void KinovaTFTree::tfUpdateHandler()
{
  this->calculatePostion();

  if ((node_->now() - last_angle_update_).seconds() > 1.0) {
    tf_update_timer_->cancel();
  }
}

}  // namespace kinova

int main(int argc, char **argv)
{
  rclcpp::init(argc, argv);
  auto node = std::make_shared<rclcpp::Node>(
    "kinova_tf_updater",
    rclcpp::NodeOptions().automatically_declare_parameters_from_overrides(true));

  std::string kinova_robotType;
  if ((argc <= 1) || (argv[argc - 1] == NULL)) {
    std::cerr << "No kinova_robotType provided in the argument!" << std::endl;
    return -1;
  }
  kinova_robotType = argv[argc - 1];
  RCLCPP_INFO(node->get_logger(), "kinova_robotType is %s.", kinova_robotType.c_str());

  kinova::KinovaTFTree KinovaTF(node, kinova_robotType);
  rclcpp::spin(node);
  return 0;
}
