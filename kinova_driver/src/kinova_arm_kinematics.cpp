#include <kinova_driver/kinova_arm_kinematics.h>
#include <kinova_driver/kinova_ros_types.h>
#include <boost/lexical_cast.hpp>

namespace kinova
{

std::string concatTfName(const std::string& prefix, const std::string name)
{
  std::stringstream ss;
  ss << prefix << name;
  return ss.str();
}
std::string concatTfName(const std::string& prefix, const std::string name, const int index)
{
  std::stringstream ss;
  ss << prefix << name << index;
  return ss.str();
}
std::vector<double> array2vector(double* array, int length)
{
  std::vector<double> result;
  for (int i = 0; i < length; i++) {
    result.push_back(array[i]);
  }
  return result;
}

KinovaKinematics::KinovaKinematics(const std::shared_ptr<rclcpp::Node>& node, std::string& kinova_robotType)
  : node_(node), kinova_robotType_(kinova_robotType)
{
  broadcaster_ = std::make_unique<tf2_ros::TransformBroadcaster>(node_);

  if (valid_kinovaRobotType(kinova_robotType_) == false) {
    RCLCPP_WARN(node_->get_logger(), "Invalid kinova_robotType error! Obtained: %s.", kinova_robotType_.c_str());
    return;
  }

  tf_prefix_ = kinova_robotType_ + "_";

  robot_category_ = kinova_robotType_[0];
  robot_category_version_ = kinova_robotType_[1] - '0';
  wrist_type_ = kinova_robotType_[2];
  arm_joint_number_ = kinova_robotType_[3] - '0';
  robot_mode_ = kinova_robotType_[4];
  finger_number_ = kinova_robotType_[5] - '0';
  int joint_total_number_ = arm_joint_number_ + finger_number_;

  auto get_d = [&](const char* name, double def) {
    if (!node_->has_parameter(name)) {
      node_->declare_parameter(name, def);
    }
    return node_->get_parameter(name).as_double();
  };

  if (kinova_robotType_.substr(0, 4) == "j2n4" || kinova_robotType_.substr(0, 4) == "m1n4") {
    D1_ = get_d("D1", 0.2755);
    if (robot_category_ == 'j') {
      D2_ = get_d("D2", 0.41);
      D3_ = get_d("D3", 0.2073);
      e2_ = get_d("e2", 0.0098);
    } else {
      D2_ = get_d("D2", 0.29);
      D3_ = get_d("D3", 0.1233);
      e2_ = get_d("e2", 0.0070);
    }
    D4_ = get_d("D4", 0.160);
    wrist_deg_ = get_d("wrist_deg", 60.0);

    double aa = wrist_deg_ / 2 * M_PI / 180.0, sa = sin(aa), s2a = sin(2 * aa);
    (void)sa;
    (void)s2a;

    double DH_a[4] = {0, D2_, 0, 0};
    double DH_d[4] = {D1_, 0, -e2_, -(D3_ + D4_)};
    double DH_alpha[4] = {M_PI / 2, M_PI, M_PI / 2, M_PI};
    double DH_theta_sign[4] = {-1, 1, 1, 1};
    double DH_theta_offset[4] = {0, -M_PI / 2, M_PI / 2, 3 / 2 * M_PI};

    DH_a_ = array2vector(DH_a, arm_joint_number_);
    DH_d_ = array2vector(DH_d, arm_joint_number_);
    DH_alpha_ = array2vector(DH_alpha, arm_joint_number_);
    DH_theta_sign_ = array2vector(DH_theta_sign, arm_joint_number_);
    DH_theta_offset_ = array2vector(DH_theta_offset, arm_joint_number_);
  } else if (kinova_robotType_.substr(0, 4) == "j2n6" || kinova_robotType_.substr(0, 4) == "m1n6") {
    D1_ = get_d("D1", 0.2755);
    if (robot_category_ == 'j') {
      D2_ = get_d("D2", 0.41);
      D3_ = get_d("D3", 0.2073);
      e2_ = get_d("e2", 0.0098);
    } else {
      D2_ = get_d("D2", 0.29);
      D3_ = get_d("D3", 0.1233);
      e2_ = get_d("e2", 0.0070);
    }
    D4_ = get_d("D4", 0.0741);
    D5_ = get_d("D5", 0.0741);
    D6_ = get_d("D6", 0.160);
    wrist_deg_ = get_d("wrist_deg", 60.0);

    double aa = wrist_deg_ / 2 * M_PI / 180.0, sa = sin(aa), s2a = sin(2 * aa);

    double DH_a[6] = {0, D2_, 0, 0, 0, 0};
    double DH_d[6] = {D1_, 0, -e2_, -(D3_ + sa / s2a * D4_), -(sa / s2a * D4_ + sa / s2a * D5_), -(sa / s2a * D5_ + D6_)};
    double DH_alpha[6] = {M_PI / 2, M_PI, M_PI / 2, 2 * aa, 2 * aa, M_PI};
    double DH_theta_sign[6] = {-1, 1, 1, 1, 1, 1};
    double DH_theta_offset[6] = {0, -M_PI / 2, +M_PI / 2, 0, -M_PI, +M_PI / 2};

    DH_a_ = array2vector(DH_a, arm_joint_number_);
    DH_d_ = array2vector(DH_d, arm_joint_number_);
    DH_alpha_ = array2vector(DH_alpha, arm_joint_number_);
    DH_theta_sign_ = array2vector(DH_theta_sign, arm_joint_number_);
    DH_theta_offset_ = array2vector(DH_theta_offset, arm_joint_number_);
  } else if (kinova_robotType_.substr(0, 4) == "j2s6") {
    D1_ = get_d("D1", 0.2755);
    D2_ = get_d("D2", 0.41);
    D3_ = get_d("D3", 0.2073);
    D4_ = get_d("D4", 0.1038);
    D5_ = get_d("D5", 0.1038);
    D6_ = get_d("D6", 0.160);
    e2_ = get_d("e2", 0.0098);

    double DH_a[6] = {0, D2_, 0, 0, 0, 0};
    double DH_d[6] = {-D1_, 0, -e2_, -(D3_ + D4_), 0, -(D5_ + D6_)};
    double DH_alpha[6] = {M_PI / 2, M_PI, M_PI / 2, M_PI / 2, M_PI / 2, M_PI};
    double DH_theta_sign[6] = {1, 1, 1, 1, 1, 1};
    double DH_theta_offset[6] = {-M_PI, M_PI / 2, M_PI / 2, 0, 0, -M_PI / 2};

    DH_a_ = array2vector(DH_a, arm_joint_number_);
    DH_d_ = array2vector(DH_d, arm_joint_number_);
    DH_alpha_ = array2vector(DH_alpha, arm_joint_number_);
    DH_theta_sign_ = array2vector(DH_theta_sign, arm_joint_number_);
    DH_theta_offset_ = array2vector(DH_theta_offset, arm_joint_number_);
  } else if (kinova_robotType_.substr(0, 4) == "j2s7") {
    D1_ = get_d("D1", 0.2755);
    D2_ = get_d("D2", 0.205);
    D3_ = get_d("D3", 0.205);
    D4_ = get_d("D4", 0.2073);
    D5_ = get_d("D5", 0.1038);
    D6_ = get_d("D6", 0.1038);
    D7_ = get_d("D7", 0.160);
    e2_ = get_d("e2", 0.0098);

    double DH_a[7] = {0, 0, 0, 0, 0, 0, 0};
    double DH_d[7] = {-D1_, 0, -(D2_ + D3_), -e2_, -(D4_ + D5_), 0, -(D6_ + D7_)};
    double DH_alpha[7] = {M_PI / 2, M_PI / 2, M_PI / 2, M_PI / 2, M_PI / 2, M_PI / 2, M_PI};
    double DH_theta_sign[7] = {-1, 1, 1, 1, 1, 1, 1};
    double DH_theta_offset[7] = {0, 0, 0, 0, 0, 0, 0};

    DH_a_ = array2vector(DH_a, arm_joint_number_);
    DH_d_ = array2vector(DH_d, arm_joint_number_);
    DH_alpha_ = array2vector(DH_alpha, arm_joint_number_);
    DH_theta_sign_ = array2vector(DH_theta_sign, arm_joint_number_);
    DH_theta_offset_ = array2vector(DH_theta_offset, arm_joint_number_);
  } else {
    printf("Please specify the kinematic of robots other than jaco and mico!\n");
  }

  (void)joint_total_number_;
  if (!node_->has_parameter("base_frame")) {
    node_->declare_parameter("base_frame", std::string("root"));
  }
  baseFrame = node_->get_parameter("base_frame").as_string();
}

geometry_msgs::msg::Transform KinovaKinematics::DHParam2Transform(float d, float theta, float a, float alpha)
{
  geometry_msgs::msg::Transform out;
  tf2::Matrix3x3 rot_matrix(
    cos(theta), -sin(theta) * cos(alpha), sin(theta) * sin(alpha),
    sin(theta), cos(theta) * cos(alpha), -cos(theta) * sin(alpha),
    0, sin(alpha), cos(alpha));
  tf2::Quaternion rotation_q;
  rot_matrix.getRotation(rotation_q);
  rotation_q.normalize();
  out.rotation.x = rotation_q.x();
  out.rotation.y = rotation_q.y();
  out.rotation.z = rotation_q.z();
  out.rotation.w = rotation_q.w();
  out.translation.x = a * cos(theta);
  out.translation.y = a * sin(theta);
  out.translation.z = d;
  return out;
}

void KinovaKinematics::updateForward(float* Q)
{
  geometry_msgs::msg::TransformStamped st;
  st.header.stamp = node_->now();
  geometry_msgs::msg::Transform transform;

  if (kinova_robotType_.substr(0, 4) == "j2s6" || kinova_robotType_.substr(0, 4) == "j2s7") {
    transform = DHParam2Transform(0, 0, 0, static_cast<float>(M_PI));
  } else {
    transform = DHParam2Transform(0, 0, 0, 0);
  }
  st.header.frame_id = baseFrame;
  st.child_frame_id = concatTfName(tf_prefix_, "link_base");
  st.transform = transform;
  broadcaster_->sendTransform(st);

  for (int i = 0; i < arm_joint_number_; i++) {
    double DH_theta_i = DH_theta_sign_[i] * Q[i] + DH_theta_offset_[i];
    transform = DHParam2Transform(
      static_cast<float>(DH_d_[i]), static_cast<float>(DH_theta_i),
      static_cast<float>(DH_a_[i]), static_cast<float>(DH_alpha_[i]));
    st.header.stamp = node_->now();
    if (i == 0) {
      st.header.frame_id = concatTfName(tf_prefix_, "link_base");
      st.child_frame_id = concatTfName(tf_prefix_, "link_1");
    } else {
      st.header.frame_id = concatTfName(tf_prefix_, "link_", i);
      st.child_frame_id = concatTfName(tf_prefix_, "link_", i + 1);
    }
    st.transform = transform;
    broadcaster_->sendTransform(st);
  }
}

}  // namespace kinova
