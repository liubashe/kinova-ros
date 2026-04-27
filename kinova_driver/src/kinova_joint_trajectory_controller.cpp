#include <kinova_driver/kinova_joint_trajectory_controller.h>
#include <angles/angles.h>
#include <rclcpp/rclcpp.hpp>
#include <boost/lexical_cast.hpp>

using namespace kinova;

static double duration_sec(const builtin_interfaces::msg::Duration &d)
{
  return static_cast<double>(d.sec) + 1e-9 * static_cast<double>(d.nanosec);
}

JointTrajectoryController::JointTrajectoryController(kinova::KinovaComm &kinova_comm, const std::shared_ptr<rclcpp::Node>& n):
    kinova_comm_(kinova_comm),
    nh_(n)
{
    std::string robot_type;
    if (!nh_->has_parameter("robot_name")) nh_->declare_parameter("robot_name", std::string("j2n6s300"));
    if (!nh_->has_parameter("robot_type")) nh_->declare_parameter("robot_type", std::string("j2n6s300"));
    prefix_ = nh_->get_parameter("robot_name").as_string();
    robot_type = nh_->get_parameter("robot_type").as_string();
    number_joint_ = static_cast<uint>(robot_type[3] - '0');

    sub_command_ = nh_->create_subscription<trajectory_msgs::msg::JointTrajectory>(
        "trajectory_controller/command", rclcpp::QoS(1),
        std::bind(&JointTrajectoryController::commandCB, this, std::placeholders::_1));

    auto pn = nh_->create_sub_node("");
    pub_joint_feedback_ = nh_->create_publisher<control_msgs::msg::JointTrajectoryControllerState>(
        "trajectory_controller/state", 1);
    pub_joint_velocity_ = pn->create_publisher<kinova_msgs::msg::JointVelocity>("in/joint_velocity", 2);

    traj_frame_id_ = "root";
    joint_names_.resize(number_joint_);
    for (uint i = 0; i<joint_names_.size(); i++) {
        joint_names_[i] = prefix_ + "_joint_" + boost::lexical_cast<std::string>(i+1);
    }

    timer_pub_joint_vel_ = nh_->create_wall_timer(
        std::chrono::milliseconds(10),
        std::bind(&JointTrajectoryController::pub_joint_vel, this));

    timer_pub_joint_vel_->cancel();

    terminate_thread_ = false;
    thread_update_state_ = new boost::thread(boost::bind(&JointTrajectoryController::update_state, this));

    traj_feedback_msg_.joint_names = joint_names_;
    traj_feedback_msg_.desired.positions.resize(joint_names_.size());
    traj_feedback_msg_.actual.positions.resize(joint_names_.size());
    traj_feedback_msg_.error.positions.resize(joint_names_.size());
    traj_feedback_msg_.desired.velocities.resize(joint_names_.size());
    traj_feedback_msg_.actual.velocities.resize(joint_names_.size());

    traj_command_points_index_ = 0;
}

JointTrajectoryController::~JointTrajectoryController()
{
    RCLCPP_WARN(nh_->get_logger(), "destruction entered!");
    {
        boost::mutex::scoped_lock terminate_lock(terminate_thread_mutex_);
        terminate_thread_ = true;
    }
    timer_pub_joint_vel_.reset();
    sub_command_.reset();
    pub_joint_feedback_.reset();
    pub_joint_velocity_.reset();
    thread_update_state_->join();
    delete thread_update_state_;
}

void JointTrajectoryController::commandCB(const trajectory_msgs::msg::JointTrajectory::SharedPtr traj_msg)
{
    bool command_abort = false;
    traj_command_points_ = traj_msg->points;
    RCLCPP_INFO_STREAM(nh_->get_logger(), "Trajectory controller received trajectory with points: " << traj_command_points_.size());

    std::vector<int> lookup(number_joint_, -1);
    for (size_t j = 0; j<number_joint_; j++) {
        for (size_t k = 0; k<traj_msg->joint_names.size(); k++)
            if(traj_msg->joint_names[k] == joint_names_[j]) {
                lookup[j] = static_cast<int>(k);
                break;
            }
        if (lookup[j] == -1) {
            RCLCPP_ERROR(nh_->get_logger(), "Joint name : %s not found in the msg.", joint_names_[j].c_str());
            command_abort = true;
            return;
        }
    }

    for (size_t j = 0; j<traj_command_points_.size(); j++) {
        if (traj_command_points_[j].positions.empty()) {
            RCLCPP_ERROR_STREAM(nh_->get_logger(), "Positions empty at point: " << j);
            command_abort = true;
            break;
        }
        if (traj_command_points_[j].positions.size() != number_joint_) {
            RCLCPP_ERROR_STREAM(nh_->get_logger(), "Position size mismatch at point " << j);
            command_abort = true;
            break;
        }
        if (!traj_command_points_[j].velocities.empty() && traj_command_points_[j].velocities.size() != number_joint_) {
            RCLCPP_ERROR_STREAM(nh_->get_logger(), "Velocity size mismatch at point " << j);
            command_abort = true;
            break;
        }
    }

    if(command_abort)
        return;

    kinova_angle_command_.resize(traj_command_points_.size());
    for (size_t i = 0; i<traj_command_points_.size(); i++) {
        kinova_angle_command_[i].InitStruct();
        if (traj_command_points_[i].velocities.size() >= number_joint_) {
            kinova_angle_command_[i].Actuator1 = traj_command_points_[i].velocities[0] *180/M_PI;
            kinova_angle_command_[i].Actuator2 = traj_command_points_[i].velocities[1] *180/M_PI;
            kinova_angle_command_[i].Actuator3 = traj_command_points_[i].velocities[2] *180/M_PI;
            kinova_angle_command_[i].Actuator4 = traj_command_points_[i].velocities[3] *180/M_PI;
            if (number_joint_>=6) {
                kinova_angle_command_[i].Actuator5 = traj_command_points_[i].velocities[4] *180/M_PI;
                kinova_angle_command_[i].Actuator6 = traj_command_points_[i].velocities[5] *180/M_PI;
                if (number_joint_==7)
                    kinova_angle_command_[i].Actuator7 = traj_command_points_[i].velocities[6] *180/M_PI;
            }
        }
    }

    time_pub_joint_vel_ = nh_->now();
    traj_command_points_index_ = 0;
    timer_pub_joint_vel_->reset();
}

void JointTrajectoryController::pub_joint_vel()
{
    kinova_msgs::msg::JointVelocity joint_velocity_msg;

    if (static_cast<size_t>(traj_command_points_index_) <  kinova_angle_command_.size() && rclcpp::ok()) {
        joint_velocity_msg.joint1 = kinova_angle_command_[traj_command_points_index_].Actuator1;
        joint_velocity_msg.joint2 = kinova_angle_command_[traj_command_points_index_].Actuator2;
        joint_velocity_msg.joint3 = kinova_angle_command_[traj_command_points_index_].Actuator3;
        joint_velocity_msg.joint4 = kinova_angle_command_[traj_command_points_index_].Actuator4;
        joint_velocity_msg.joint5 = kinova_angle_command_[traj_command_points_index_].Actuator5;
        joint_velocity_msg.joint6 = kinova_angle_command_[traj_command_points_index_].Actuator6;
        joint_velocity_msg.joint7 = kinova_angle_command_[traj_command_points_index_].Actuator7;

        pub_joint_velocity_->publish(joint_velocity_msg);

        double elapsed = (nh_->now() - time_pub_joint_vel_).seconds();
        double target_t = duration_sec(traj_command_points_[traj_command_points_index_].time_from_start);
        if( elapsed >= target_t) {
            RCLCPP_INFO_STREAM(nh_->get_logger(), "Moved to point " << traj_command_points_index_++);
        }
    } else {
        joint_velocity_msg.joint1 = 0;
        joint_velocity_msg.joint2 = 0;
        joint_velocity_msg.joint3 = 0;
        joint_velocity_msg.joint4 = 0;
        joint_velocity_msg.joint5 = 0;
        joint_velocity_msg.joint6 = 0;
        joint_velocity_msg.joint7 = 0;
        traj_command_points_.clear();
        traj_command_points_index_ = 0;
        timer_pub_joint_vel_->cancel();
    }
}

void JointTrajectoryController::update_state()
{
    rclcpp::Rate update_rate(10);
    previous_pub_ = nh_->now();
    while (rclcpp::ok()) {
        {
            boost::mutex::scoped_lock terminate_lock(terminate_thread_mutex_);
            if (terminate_thread_) {
                break;
            }
        }

        traj_feedback_msg_.header.frame_id = traj_frame_id_;
        traj_feedback_msg_.header.stamp = nh_->now();
        KinovaAngles current_joint_angles;
        KinovaAngles current_joint_velocity;
        AngularPosition current_joint_command;

        kinova_comm_.getAngularCommand(current_joint_command);
        kinova_comm_.getJointAngles(current_joint_angles);
        kinova_comm_.getJointVelocities(current_joint_velocity);

        auto &dp = traj_feedback_msg_.desired.positions;
        auto &ap = traj_feedback_msg_.actual.positions;
        auto &ep = traj_feedback_msg_.error.positions;
        auto &av = traj_feedback_msg_.actual.velocities;

        dp[0] = current_joint_command.Actuators.Actuator1 *M_PI/180;
        dp[1] = current_joint_command.Actuators.Actuator2 *M_PI/180;
        dp[2] = current_joint_command.Actuators.Actuator3 *M_PI/180;
        dp[3] = current_joint_command.Actuators.Actuator4 *M_PI/180;
        if (number_joint_>=6) {
            dp[4] = current_joint_command.Actuators.Actuator5 *M_PI/180;
            dp[5] = current_joint_command.Actuators.Actuator6 *M_PI/180;
            if (number_joint_==7)
                dp[6] = current_joint_command.Actuators.Actuator7 *M_PI/180;
        }

        ap[0] = current_joint_angles.Actuator1 *M_PI/180;
        ap[1] = current_joint_angles.Actuator2 *M_PI/180;
        ap[2] = current_joint_angles.Actuator3 *M_PI/180;
        ap[3] = current_joint_angles.Actuator4 *M_PI/180;
        if (number_joint_>=6) {
            ap[4] = current_joint_angles.Actuator5 *M_PI/180;
            ap[5] = current_joint_angles.Actuator6 *M_PI/180;
            if (number_joint_==7)
                ap[6] = current_joint_angles.Actuator7 *M_PI/180;
        }

        av[0] = current_joint_velocity.Actuator1 *M_PI/180;
        av[1] = current_joint_velocity.Actuator2 *M_PI/180;
        av[2] = current_joint_velocity.Actuator3 *M_PI/180;
        av[3] = current_joint_velocity.Actuator4 *M_PI/180;
        if (number_joint_>=6) {
            av[4] = current_joint_velocity.Actuator5 *M_PI/180;
            av[5] = current_joint_velocity.Actuator6 *M_PI/180;
            if (number_joint_==7)
                av[6] = current_joint_velocity.Actuator7 *M_PI/180;
        }

        for (size_t j = 0; j<joint_names_.size(); j++) {
            ep[j] = ap[j] - dp[j];
        }

        pub_joint_feedback_->publish(traj_feedback_msg_);
        previous_pub_ = nh_->now();
        update_rate.sleep();
    }
}
