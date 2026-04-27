//============================================================================
// kinova_arm.cpp — ROS 2
//============================================================================

#include "kinova_driver/kinova_arm.h"
#include <string>
#include <boost/lexical_cast.hpp>
#include <kinova_driver/kinova_ros_types.h>
#include <rclcpp/rclcpp.hpp>

namespace
{
inline void convertKinDeg(double& qd)
{
    static const double PI_180 = (M_PI / 180.0);
    if (qd > 180.0) {
        qd -= 360.0;
    }
    qd *= PI_180;
}

inline void convertKinDeg(std::vector<double>& qds)
{
    for (size_t i = 0; i < qds.size(); ++i) {
        convertKinDeg(qds[i]);
    }
}

inline void convertKinDeg(geometry_msgs::msg::Vector3& qds)
{
    convertKinDeg(qds.x);
    convertKinDeg(qds.y);
    convertKinDeg(qds.z);
}
}

namespace kinova
{

KinovaArm::KinovaArm(KinovaComm &arm, const std::shared_ptr<rclcpp::Node>& node,
                     const std::string &kinova_robotType, const std::string &kinova_robotName)
    : node_(node), kinova_comm_(arm), kinova_robotType_(kinova_robotType), kinova_robotName_(kinova_robotName)
{
    for (int i = 0; i < COMMAND_SIZE; i++) {
      l_joint_torque_[i] = 0;
      l_force_cmd_[i] = 0;
    }

    if (valid_kinovaRobotType(kinova_robotType_) == false) {
        RCLCPP_WARN(node_->get_logger(), "Invalid kinova_robotType error! Obtained: %s.", kinova_robotType_.c_str());
        return;
    }

    tf_prefix_ = kinova_robotName_ + "_";

    robot_category_ = kinova_robotType_[0];
    robot_category_version_ = kinova_robotType_[1]-'0';
    wrist_type_ = kinova_robotType_[2];
    arm_joint_number_ = kinova_robotType_[3]-'0';
    robot_mode_ = kinova_robotType_[4];
    finger_number_ = kinova_robotType_[5]-'0';
    joint_total_number_ = arm_joint_number_ + 2*finger_number_;

    if (robot_category_=='j') {
        if (arm_joint_number_ == 6) {
            if (wrist_type_ == 'n')
                robot_type_ = JACOV2_6DOF_SERVICE;
            else
                robot_type_ = SPHERICAL_6DOF_SERVICE;
        }
        else if (arm_joint_number_ == 4) {
            robot_type_ = JACOV2_4DOF_SERVICE;
        }
        else if (arm_joint_number_ == 7) {
            robot_type_ = SPHERICAL_7DOF_SERVICE;
        }
    }
    else if (robot_category_ == 'm') {
        if (arm_joint_number_ == 6)
            robot_type_ = MICO_6DOF_SERVICE;
        else if (arm_joint_number_ == 4)
            robot_type_ = MICO_4DOF_SERVICE;
    }
    else if (robot_category_ == 'r') {
    }
    else {
    }

    bool is_jaco_v1_fingers = false;
    if (!node_->has_parameter("use_jaco_v1_fingers")) {
      node_->declare_parameter("use_jaco_v1_fingers", false);
    }
    is_jaco_v1_fingers = node_->get_parameter("use_jaco_v1_fingers").as_bool();
    if (is_jaco_v1_fingers) {
        finger_conv_ratio_= 1.4;
    }
    else {
        finger_conv_ratio_= 80.0 / 6800.0;
    }

    joint_names_.resize(joint_total_number_);
    for (int i = 0; i<arm_joint_number_; i++) {
        joint_names_[i] = tf_prefix_ + "joint_" + boost::lexical_cast<std::string>(i+1);
    }
    for (int i = 0; i<finger_number_; i++) {
        joint_names_[arm_joint_number_+i] = tf_prefix_ + "joint_finger_" + boost::lexical_cast<std::string>(i+1);
    }
    for (int i = 0; i<finger_number_; i++) {
        joint_names_[arm_joint_number_+finger_number_+i] = tf_prefix_ + "joint_finger_tip_" + boost::lexical_cast<std::string>(i+1);
    }

    stop_service_ = node_->create_service<kinova_msgs::srv::Stop>("in/stop",
        std::bind(&KinovaArm::stopServiceCallback, this, std::placeholders::_1, std::placeholders::_2));
    start_service_ = node_->create_service<kinova_msgs::srv::Start>("in/start",
        std::bind(&KinovaArm::startServiceCallback, this, std::placeholders::_1, std::placeholders::_2));
    homing_service_ = node_->create_service<kinova_msgs::srv::HomeArm>("in/home_arm",
        std::bind(&KinovaArm::homeArmServiceCallback, this, std::placeholders::_1, std::placeholders::_2));
    add_trajectory_ = node_->create_service<kinova_msgs::srv::AddPoseToCartesianTrajectory>(
        "in/add_pose_to_Cartesian_trajectory",
        std::bind(&KinovaArm::addCartesianPoseToTrajectory, this, std::placeholders::_1, std::placeholders::_2));
    clear_trajectories_ = node_->create_service<kinova_msgs::srv::ClearTrajectories>("in/clear_trajectories",
        std::bind(&KinovaArm::clearTrajectoriesServiceCallback, this, std::placeholders::_1, std::placeholders::_2));

    set_force_control_params_service_ = node_->create_service<kinova_msgs::srv::SetForceControlParams>(
        "in/set_force_control_params",
        std::bind(&KinovaArm::setForceControlParamsCallback, this, std::placeholders::_1, std::placeholders::_2));
    start_force_control_service_ = node_->create_service<kinova_msgs::srv::Start>("in/start_force_control",
        std::bind(&KinovaArm::startForceControlCallback, this, std::placeholders::_1, std::placeholders::_2));
    stop_force_control_service_ = node_->create_service<kinova_msgs::srv::Stop>("in/stop_force_control",
        std::bind(&KinovaArm::stopForceControlCallback, this, std::placeholders::_1, std::placeholders::_2));
    set_actuator_torques_to_zero_ = node_->create_service<kinova_msgs::srv::ZeroTorques>("in/set_zero_torques",
        std::bind(&KinovaArm::setJointTorquesToZeroService, this, std::placeholders::_1, std::placeholders::_2));
    run_COM_parameter_estimation_service_ = node_->create_service<kinova_msgs::srv::RunCOMParametersEstimation>(
        "in/run_COM_parameters_estimation",
        std::bind(&KinovaArm::runCOMParameterEstimationService, this, std::placeholders::_1, std::placeholders::_2));

    set_end_effector_offset_service_ = node_->create_service<kinova_msgs::srv::SetEndEffectorOffset>(
        "in/set_end_effector_offset",
        std::bind(&KinovaArm::setEndEffectorOffsetCallback, this, std::placeholders::_1, std::placeholders::_2));

    start_null_space_service_ = node_->create_service<kinova_msgs::srv::SetNullSpaceModeState>(
        "in/set_null_space_mode_state",
        std::bind(&KinovaArm::ActivateNullSpaceModeCallback, this, std::placeholders::_1, std::placeholders::_2));
    set_torque_control_mode_service_ = node_->create_service<kinova_msgs::srv::SetTorqueControlMode>(
        "in/set_torque_control_mode",
        std::bind(&KinovaArm::setTorqueControlModeService, this, std::placeholders::_1, std::placeholders::_2));
    set_torque_control_parameters_service_ = node_->create_service<kinova_msgs::srv::SetTorqueControlParameters>(
        "in/set_torque_control_parameters",
        std::bind(&KinovaArm::setTorqueControlParametersService, this, std::placeholders::_1, std::placeholders::_2));

    joint_angles_publisher_ = node_->create_publisher<kinova_msgs::msg::JointAngles>("out/joint_angles", 2);
    joint_torque_publisher_ = node_->create_publisher<kinova_msgs::msg::JointAngles>("out/joint_torques", 2);
    joint_state_publisher_ = node_->create_publisher<sensor_msgs::msg::JointState>("out/joint_state", 2);
    tool_position_publisher_ = node_->create_publisher<geometry_msgs::msg::PoseStamped>("out/tool_pose", 2);
    tool_wrench_publisher_ = node_->create_publisher<geometry_msgs::msg::WrenchStamped>("out/tool_wrench", 2);
    finger_position_publisher_ = node_->create_publisher<kinova_msgs::msg::FingerPosition>("out/finger_position", 2);
    joint_command_publisher_ = node_->create_publisher<kinova_msgs::msg::JointAngles>("out/joint_command", 2);
    cartesian_command_publisher_ = node_->create_publisher<kinova_msgs::msg::KinovaPose>("out/cartesian_command", 2);

    joint_velocity_subscriber_ = node_->create_subscription<kinova_msgs::msg::JointVelocity>(
        "in/joint_velocity", rclcpp::QoS(1),
        std::bind(&KinovaArm::jointVelocityCallback, this, std::placeholders::_1));
    cartesian_velocity_subscriber_ = node_->create_subscription<kinova_msgs::msg::PoseVelocity>(
        "in/cartesian_velocity", rclcpp::QoS(1),
        std::bind(&KinovaArm::cartesianVelocityCallback, this, std::placeholders::_1));
    cartesian_velocity_with_fingers_subscriber_ = node_->create_subscription<kinova_msgs::msg::PoseVelocityWithFingers>(
        "in/cartesian_velocity_with_fingers", rclcpp::QoS(1),
        std::bind(&KinovaArm::cartesianVelocityWithFingersCallback, this, std::placeholders::_1));
    cartesian_velocity_with_finger_velocity_subscriber_ =
        node_->create_subscription<kinova_msgs::msg::PoseVelocityWithFingerVelocity>(
        "in/cartesian_velocity_with_finger_velocity", rclcpp::QoS(1),
        std::bind(&KinovaArm::cartesianVelocityWithFingerVelocityCallback, this, std::placeholders::_1));
    joint_torque_subscriber_ = node_->create_subscription<kinova_msgs::msg::JointTorque>(
        "in/joint_torque", rclcpp::QoS(1),
        std::bind(&KinovaArm::jointTorqueSubscriberCallback, this, std::placeholders::_1));
    cartesian_force_subscriber_ = node_->create_subscription<kinova_msgs::msg::CartesianForce>(
        "in/cartesian_force", rclcpp::QoS(1),
        std::bind(&KinovaArm::forceSubscriberCallback, this, std::placeholders::_1));

    if (!node_->has_parameter("status_interval_seconds")) {
      node_->declare_parameter("status_interval_seconds", 0.1);
    }
    status_interval_seconds_ = node_->get_parameter("status_interval_seconds").as_double();

    if (!node_->has_parameter("convert_joint_velocities")) {
      node_->declare_parameter("convert_joint_velocities", true);
    }
    convert_joint_velocities_ = node_->get_parameter("convert_joint_velocities").as_bool();

    status_timer_ = node_->create_wall_timer(
        std::chrono::duration<double>(status_interval_seconds_),
        std::bind(&KinovaArm::statusTimer, this));

    RCLCPP_INFO(node_->get_logger(), "The arm is ready to use.");
}


KinovaArm::~KinovaArm()
{
}


void KinovaArm::homeArmServiceCallback(
    const std::shared_ptr<kinova_msgs::srv::HomeArm::Request> req,
    std::shared_ptr<kinova_msgs::srv::HomeArm::Response> res)
{
    (void)req;
    kinova_comm_.homeArm();
    kinova_comm_.initFingers();
    res->homearm_result = "KINOVA ARM HAS BEEN RETURNED HOME";
}

void KinovaArm::ActivateNullSpaceModeCallback(
    const std::shared_ptr<kinova_msgs::srv::SetNullSpaceModeState::Request> req,
    std::shared_ptr<kinova_msgs::srv::SetNullSpaceModeState::Response> res)
{
    (void)res;
    kinova_comm_.SetRedundantJointNullSpaceMotion(req->state);
}

void KinovaArm::setTorqueControlModeService(
    const std::shared_ptr<kinova_msgs::srv::SetTorqueControlMode::Request> req,
    std::shared_ptr<kinova_msgs::srv::SetTorqueControlMode::Response> res)
{
    (void)res;
    kinova_comm_.SetTorqueControlState(req->state);
}

void KinovaArm::setTorqueControlParametersService(
    const std::shared_ptr<kinova_msgs::srv::SetTorqueControlParameters::Request> req,
    std::shared_ptr<kinova_msgs::srv::SetTorqueControlParameters::Response> res)
{
    (void)req;
    (void)res;
    float safetyFactor = 1.0f;
    if (!node_->has_parameter("torque_parameters.safety_factor")) {
      node_->declare_parameter("torque_parameters.safety_factor", 1.0);
    }
    safetyFactor = static_cast<float>(node_->get_parameter("torque_parameters.safety_factor").as_double());
    kinova_comm_.setToquesControlSafetyFactor(safetyFactor);

    if (node_->has_parameter("payload")) {
      auto p = node_->get_parameter("payload");
      if (p.get_type() == rclcpp::ParameterType::PARAMETER_DOUBLE_ARRAY) {
        std::vector<double> pd = p.as_double_array();
        std::vector<float> payload(pd.begin(), pd.end());
        kinova_comm_.setPayload(payload);
      }
    }

    if (node_->has_parameter("torque_parameters.torque_min") &&
        node_->has_parameter("torque_parameters.torque_max")) {
        auto pmin = node_->get_parameter("torque_parameters.torque_min").as_double_array();
        auto pmax = node_->get_parameter("torque_parameters.torque_max").as_double_array();
        AngularInfo min_torque_info{}, max_torque_info{};
        float *min_torque_actuator = &(min_torque_info.Actuator1);
        float *max_torque_actuator = &(max_torque_info.Actuator1);
        size_t n = std::min(pmin.size(), pmax.size());
        for (size_t i = 0; i < n && i < 7u; i++) {
            min_torque_actuator[i] = static_cast<float>(pmin[i]);
            max_torque_actuator[i] = static_cast<float>(pmax[i]);
        }
        kinova_comm_.setJointTorqueMinMax(min_torque_info,max_torque_info);
    }

    if (node_->has_parameter("torque_parameters.com_parameters")) {
        auto pc = node_->get_parameter("torque_parameters.com_parameters").as_double_array();
        std::vector<float> com_parameters(pc.begin(), pc.end());
        bool use_estimated_COM = true;
        if (!node_->has_parameter("torque_parameters.use_estimated_COM_parameters")) {
          node_->declare_parameter("torque_parameters.use_estimated_COM_parameters", true);
        }
        use_estimated_COM = node_->get_parameter("torque_parameters.use_estimated_COM_parameters").as_bool();
        if (use_estimated_COM == true)
            kinova_comm_.setRobotCOMParam(OPTIMAL,com_parameters);
        else
            kinova_comm_.setRobotCOMParam(MANUAL_INPUT,com_parameters);
    }
}

void KinovaArm::jointVelocityCallback(const kinova_msgs::msg::JointVelocity::SharedPtr joint_vel)
{
    if (!kinova_comm_.isStopped()) {
        joint_velocities_.Actuator1 = joint_vel->joint1;
        joint_velocities_.Actuator2 = joint_vel->joint2;
        joint_velocities_.Actuator3 = joint_vel->joint3;
        joint_velocities_.Actuator4 = joint_vel->joint4;
        joint_velocities_.Actuator5 = joint_vel->joint5;
        joint_velocities_.Actuator6 = joint_vel->joint6;
        joint_velocities_.Actuator7 = joint_vel->joint7;
        kinova_comm_.setJointVelocities(joint_velocities_);
    }
}

void KinovaArm::jointTorqueSubscriberCallback(const kinova_msgs::msg::JointTorque::SharedPtr joint_torque)
{
    if (!kinova_comm_.isStopped()) {
        l_joint_torque_[0] = joint_torque->joint1;
        l_joint_torque_[1] = joint_torque->joint2;
        l_joint_torque_[2] = joint_torque->joint3;
        l_joint_torque_[3] = joint_torque->joint4;
        l_joint_torque_[4] = joint_torque->joint5;
        l_joint_torque_[5] = joint_torque->joint6;
        l_joint_torque_[6] = joint_torque->joint7;
        kinova_comm_.setJointTorques(l_joint_torque_);
    }
}

void KinovaArm::forceSubscriberCallback(const kinova_msgs::msg::CartesianForce::SharedPtr force)
{
    if (!kinova_comm_.isStopped()) {
        l_force_cmd_[0] = force->force_x;
        l_force_cmd_[1] = force->force_y;
        l_force_cmd_[2] = force->force_z;
        l_force_cmd_[3] = force->torque_x;
        l_force_cmd_[4] = force->torque_y;
        l_force_cmd_[5] = force->torque_z;
        kinova_comm_.sendCartesianForceCommand(l_force_cmd_);
    }
}

void KinovaArm::stopServiceCallback(
    const std::shared_ptr<kinova_msgs::srv::Stop::Request> req,
    std::shared_ptr<kinova_msgs::srv::Stop::Response> res)
{
    (void)req;
    kinova_comm_.stopAPI();
    res->stop_result = "Arm stopped";
    RCLCPP_DEBUG(node_->get_logger(), "Arm stop requested");
}

void KinovaArm::startServiceCallback(
    const std::shared_ptr<kinova_msgs::srv::Start::Request> req,
    std::shared_ptr<kinova_msgs::srv::Start::Response> res)
{
    (void)req;
    kinova_comm_.startAPI();
    res->start_result = "Arm started";
    RCLCPP_DEBUG(node_->get_logger(), "Arm start requested");
}

void KinovaArm::addCartesianPoseToTrajectory(
    const std::shared_ptr<kinova_msgs::srv::AddPoseToCartesianTrajectory::Request> req,
    std::shared_ptr<kinova_msgs::srv::AddPoseToCartesianTrajectory::Response> res)
{
    (void)res;
    KinovaPose pose;
    pose.X = req->x;
    pose.Y = req->y;
    pose.Z = req->z;
    pose.ThetaX = req->theta_x;
    pose.ThetaY = req->theta_y;
    pose.ThetaZ = req->theta_z;
    kinova_comm_.setCartesianPosition(pose,false);
}

void KinovaArm::clearTrajectoriesServiceCallback(
    const std::shared_ptr<kinova_msgs::srv::ClearTrajectories::Request> req,
    std::shared_ptr<kinova_msgs::srv::ClearTrajectories::Response> res)
{
    (void)req;
    (void)res;
    kinova_comm_.eraseAllTrajectories();
}

void KinovaArm::setForceControlParamsCallback(
    const std::shared_ptr<kinova_msgs::srv::SetForceControlParams::Request> req,
    std::shared_ptr<kinova_msgs::srv::SetForceControlParams::Response> res)
{
    (void)res;
    CartesianInfo inertia{}, damping{}, force_min{}, force_max{};
    inertia.X      = req->inertia_linear.x;
    inertia.Y      = req->inertia_linear.y;
    inertia.Z      = req->inertia_linear.z;
    inertia.ThetaX = req->inertia_angular.x;
    inertia.ThetaY = req->inertia_angular.y;
    inertia.ThetaZ = req->inertia_angular.z;
    damping.X      = req->damping_linear.x;
    damping.Y      = req->damping_linear.y;
    damping.Z      = req->damping_linear.z;
    damping.ThetaX = req->damping_angular.x;
    damping.ThetaY = req->damping_angular.y;
    damping.ThetaZ = req->damping_angular.z;
    kinova_comm_.setCartesianInertiaDamping(inertia, damping);
    force_min.X      = req->force_min_linear.x;
    force_min.Y      = req->force_min_linear.y;
    force_min.Z      = req->force_min_linear.z;
    force_min.ThetaX = req->force_min_angular.x;
    force_min.ThetaY = req->force_min_angular.y;
    force_min.ThetaZ = req->force_min_angular.z;
    force_max.X      = req->force_max_linear.x;
    force_max.Y      = req->force_max_linear.y;
    force_max.Z      = req->force_max_linear.z;
    force_max.ThetaX = req->force_max_angular.x;
    force_max.ThetaY = req->force_max_angular.y;
    force_max.ThetaZ = req->force_max_angular.z;
    kinova_comm_.setCartesianForceMinMax(force_min, force_max);
}

void KinovaArm::startForceControlCallback(
    const std::shared_ptr<kinova_msgs::srv::Start::Request> req,
    std::shared_ptr<kinova_msgs::srv::Start::Response> res)
{
    (void)req;
    kinova_comm_.startForceControl();
    res->start_result = "Start force control requested.";
}

void KinovaArm::stopForceControlCallback(
    const std::shared_ptr<kinova_msgs::srv::Stop::Request> req,
    std::shared_ptr<kinova_msgs::srv::Stop::Response> res)
{
    (void)req;
    kinova_comm_.stopForceControl();
    res->stop_result = "Stop force control requested.";
}

void KinovaArm::setJointTorquesToZeroService(
    const std::shared_ptr<kinova_msgs::srv::ZeroTorques::Request> req,
    std::shared_ptr<kinova_msgs::srv::ZeroTorques::Response> res)
{
    (void)req;
    (void)res;
    kinova_comm_.setZeroTorque();
}

void KinovaArm::runCOMParameterEstimationService(
    const std::shared_ptr<kinova_msgs::srv::RunCOMParametersEstimation::Request> req,
    std::shared_ptr<kinova_msgs::srv::RunCOMParametersEstimation::Response> res)
{
    (void)req;
    (void)res;
    kinova_comm_.runCOMParameterEstimation(robot_type_);
}

void KinovaArm::setEndEffectorOffsetCallback(
    const std::shared_ptr<kinova_msgs::srv::SetEndEffectorOffset::Request> req,
    std::shared_ptr<kinova_msgs::srv::SetEndEffectorOffset::Response> res)
{
    (void)res;
    kinova_comm_.setEndEffectorOffset(req->status, req->offset.x, req->offset.y, req->offset.z);
}

void KinovaArm::cartesianVelocityCallback(const kinova_msgs::msg::PoseVelocity::SharedPtr cartesian_vel)
{
    if (!kinova_comm_.isStopped()) {
        cartesian_velocities_.X = cartesian_vel->twist_linear_x;
        cartesian_velocities_.Y = cartesian_vel->twist_linear_y;
        cartesian_velocities_.Z = cartesian_vel->twist_linear_z;
        cartesian_velocities_.ThetaX = cartesian_vel->twist_angular_x;
        cartesian_velocities_.ThetaY = cartesian_vel->twist_angular_y;
        cartesian_velocities_.ThetaZ = cartesian_vel->twist_angular_z;
        kinova_comm_.setCartesianVelocities(cartesian_velocities_);
    }
}

void KinovaArm::cartesianVelocityWithFingersCallback(
    const kinova_msgs::msg::PoseVelocityWithFingers::SharedPtr cartesian_vel_with_fingers)
{
    if (!kinova_comm_.isStopped()) {
        cartesian_velocities_.X = cartesian_vel_with_fingers->twist_linear_x;
        cartesian_velocities_.Y = cartesian_vel_with_fingers->twist_linear_y;
        cartesian_velocities_.Z = cartesian_vel_with_fingers->twist_linear_z;
        cartesian_velocities_.ThetaX = cartesian_vel_with_fingers->twist_angular_x;
        cartesian_velocities_.ThetaY = cartesian_vel_with_fingers->twist_angular_y;
        cartesian_velocities_.ThetaZ = cartesian_vel_with_fingers->twist_angular_z;
        float finger_max_turn = 6800.0f;
        float fingers_closure_percentage = cartesian_vel_with_fingers->fingers_closure_percentage;
        FingerAngles fingers;
        kinova_comm_.getFingerPositions(fingers);
        float error = fingers_closure_percentage / 100.0f * finger_max_turn - fingers.Finger1;
        float kp = 2.0f;
        float command = 0.0f;
        if (fabs(error) > 20.0f) {
            command = kp * error;
        }
        fingers.Finger1 = command;
        fingers.Finger2 = command;
        fingers.Finger3 = command;
        kinova_comm_.setCartesianVelocitiesWithFingers(cartesian_velocities_, fingers);
    }
}

void KinovaArm::cartesianVelocityWithFingerVelocityCallback(
    const kinova_msgs::msg::PoseVelocityWithFingerVelocity::SharedPtr cartesian_vel_with_finger_velocity)
{
    if (!kinova_comm_.isStopped()) {
        cartesian_velocities_.X = cartesian_vel_with_finger_velocity->twist_linear_x;
        cartesian_velocities_.Y = cartesian_vel_with_finger_velocity->twist_linear_y;
        cartesian_velocities_.Z = cartesian_vel_with_finger_velocity->twist_linear_z;
        cartesian_velocities_.ThetaX = cartesian_vel_with_finger_velocity->twist_angular_x;
        cartesian_velocities_.ThetaY = cartesian_vel_with_finger_velocity->twist_angular_y;
        cartesian_velocities_.ThetaZ = cartesian_vel_with_finger_velocity->twist_angular_z;
        FingerAngles fingers;
        fingers.Finger1 = cartesian_vel_with_finger_velocity->finger1;
        fingers.Finger2 = cartesian_vel_with_finger_velocity->finger2;
        fingers.Finger3 = cartesian_vel_with_finger_velocity->finger3;
        kinova_comm_.setCartesianVelocitiesWithFingerVelocity(cartesian_velocities_, fingers);
    }
}

void KinovaArm::publishJointAngles(void)
{
    FingerAngles fingers;
    kinova_comm_.getFingerPositions(fingers);

    if (arm_joint_number_ != 4 && arm_joint_number_ != 6 && arm_joint_number_ != 7) {
         RCLCPP_WARN_THROTTLE(node_->get_logger(), *node_->get_clock(), 5000,
           "The joint_state publisher only supports 4, 6 and 7 DOF for now.: %d", arm_joint_number_);
    }

    KinovaAngles current_angles;
    kinova_comm_.getJointAngles(current_angles);
    kinova_msgs::msg::JointAngles kinova_angles = current_angles.constructAnglesMsg();

    AngularPosition joint_command;
    kinova_comm_.getAngularCommand(joint_command);
    kinova_msgs::msg::JointAngles joint_command_msg = KinovaAngles(joint_command.Actuators).constructAnglesMsg();

    sensor_msgs::msg::JointState joint_state;
    joint_state.name = joint_names_;
    joint_state.header.stamp = node_->now();

    joint_state.position.resize(joint_total_number_);
    joint_state.position[0] = kinova_angles.joint1 * M_PI/180;
    joint_state.position[1] = kinova_angles.joint2 * M_PI/180;
    joint_state.position[2] = kinova_angles.joint3 * M_PI/180;
    joint_state.position[3] = kinova_angles.joint4 * M_PI/180;
    if (arm_joint_number_ >= 6) {
        joint_state.position[4] = kinova_angles.joint5 * M_PI/180;
        joint_state.position[5] = kinova_angles.joint6 * M_PI/180;
    }
    if (arm_joint_number_ == 7) {
         joint_state.position[6] = kinova_angles.joint7 * M_PI/180;
    }

    if(finger_number_==2) {
        joint_state.position[joint_total_number_-4] = fingers.Finger1 * finger_conv_ratio_ * M_PI/180;
        joint_state.position[joint_total_number_-3] = fingers.Finger2 * finger_conv_ratio_ * M_PI/180;
        joint_state.position[joint_total_number_-2] = 0;
        joint_state.position[joint_total_number_-1] = 0;
    }
    else if(finger_number_==3) {
        joint_state.position[joint_total_number_-6] = fingers.Finger1 * finger_conv_ratio_ * M_PI/180;
        joint_state.position[joint_total_number_-5] = fingers.Finger2 * finger_conv_ratio_ * M_PI/180;
        joint_state.position[joint_total_number_-4] = fingers.Finger3 * finger_conv_ratio_ * M_PI/180;
        joint_state.position[joint_total_number_-3] = 0;
        joint_state.position[joint_total_number_-2] = 0;
        joint_state.position[joint_total_number_-1] = 0;
    }

    KinovaAngles current_vels;
    kinova_comm_.getJointVelocities(current_vels);
    joint_state.velocity.resize(joint_total_number_);
    joint_state.velocity[0] = current_vels.Actuator1;
    joint_state.velocity[1] = current_vels.Actuator2;
    joint_state.velocity[2] = current_vels.Actuator3;
    joint_state.velocity[3] = current_vels.Actuator4;
    for(int fi=arm_joint_number_; fi<joint_total_number_; fi++) {
        joint_state.velocity[fi] = 0;
    }
    if (arm_joint_number_ >= 6) {
        joint_state.velocity[4] = current_vels.Actuator5;
        joint_state.velocity[5] = current_vels.Actuator6;
    }
    if (arm_joint_number_ == 7) {
        joint_state.velocity[6] = current_vels.Actuator7;
    }

    if (convert_joint_velocities_) {
        convertKinDeg(joint_state.velocity);
    }

    KinovaAngles joint_tqs;
    bool gravity_comp = false;
    if (!node_->has_parameter("torque_parameters.publish_torque_with_gravity_compensation")) {
      node_->declare_parameter("torque_parameters.publish_torque_with_gravity_compensation", false);
    }
    gravity_comp = node_->get_parameter("torque_parameters.publish_torque_with_gravity_compensation").as_bool();
    if (gravity_comp==true)
      kinova_comm_.getGravityCompensatedTorques(joint_tqs);
    else
      kinova_comm_.getJointTorques(joint_tqs);
    joint_torque_publisher_->publish(joint_tqs.constructAnglesMsg());

    joint_state.effort.resize(joint_total_number_);
    joint_state.effort[0] = joint_tqs.Actuator1;
    joint_state.effort[1] = joint_tqs.Actuator2;
    joint_state.effort[2] = joint_tqs.Actuator3;
    joint_state.effort[3] = joint_tqs.Actuator4;
    for(int fi=arm_joint_number_; fi<joint_total_number_; fi++) {
        joint_state.effort[fi] = 0;
    }
    if (arm_joint_number_ >= 6) {
        joint_state.effort[4] = joint_tqs.Actuator5;
        joint_state.effort[5] = joint_tqs.Actuator6;
    }
    if (arm_joint_number_ == 7) {
        joint_state.effort[6] = joint_tqs.Actuator7;
    }

    joint_angles_publisher_->publish(kinova_angles);
    joint_command_publisher_->publish(joint_command_msg);
    joint_state_publisher_->publish(joint_state);
}

void KinovaArm::publishToolPosition(void)
{
    KinovaPose pose;
    geometry_msgs::msg::PoseStamped current_position;
    kinova_comm_.getCartesianPosition(pose);
    CartesianPosition cartesian_command;
    kinova_comm_.getCartesianCommand(cartesian_command);
    kinova_msgs::msg::KinovaPose cartesian_command_msg =
        KinovaPose(cartesian_command.Coordinates).constructKinovaPoseMsg();
    current_position.pose = pose.constructPoseMsg();
    current_position.header.stamp = node_->now();
    current_position.header.frame_id = tf_prefix_ + "link_base";
    tool_position_publisher_->publish(current_position);
    cartesian_command_publisher_->publish(cartesian_command_msg);
}

void KinovaArm::publishToolWrench(void)
{
    KinovaPose wrench;
    geometry_msgs::msg::WrenchStamped current_wrench;
    kinova_comm_.getCartesianForce(wrench);
    current_wrench.wrench = wrench.constructWrenchMsg();
    current_wrench.header.stamp = node_->now();
    current_wrench.header.frame_id = tf_prefix_ + "link_base";
    if (convert_joint_velocities_) {
        convertKinDeg(current_wrench.wrench.torque);
    }
    tool_wrench_publisher_->publish(current_wrench);
}

void KinovaArm::publishFingerPosition(void)
{
    FingerAngles fingers;
    kinova_comm_.getFingerPositions(fingers);
    finger_position_publisher_->publish(fingers.constructFingersMsg());
}

void KinovaArm::statusTimer()
{
    publishJointAngles();
    publishToolPosition();
    publishToolWrench();
    publishFingerPosition();
}

}  // namespace kinova
