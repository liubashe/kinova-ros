#include "kinova_driver/kinova_tool_pose_action.h"
#include "kinova_driver/kinova_ros_types.h"
#include <tf2_geometry_msgs/tf2_geometry_msgs.hpp>
#include <chrono>

namespace kinova
{

KinovaPoseActionServer::KinovaPoseActionServer(
    KinovaComm &arm_comm, const std::shared_ptr<rclcpp::Node>& node,
    const std::string &kinova_robotType, const std::string &kinova_robotName)
    : node_(node->create_sub_node("pose_action")),
      logger_(node_->get_logger()),
      kinova_robotType_(kinova_robotType),
      kinova_robotName_(kinova_robotName),
      arm_comm_(arm_comm),
      tf_buffer_(std::make_shared<tf2_ros::Buffer>(node->get_clock())),
      tf_listener_(std::make_shared<tf2_ros::TransformListener>(*tf_buffer_, node, false))
{
    double position_tolerance = 0.01;
    double EulerAngle_tolerance = 2.0*M_PI/180;
    if (!node_->has_parameter("stall_interval_seconds")) node_->declare_parameter("stall_interval_seconds", 1.0);
    if (!node_->has_parameter("stall_threshold")) node_->declare_parameter("stall_threshold", 0.005);
    if (!node_->has_parameter("rate_hz")) node_->declare_parameter("rate_hz", 10.0);
    if (!node_->has_parameter("position_tolerance")) node_->declare_parameter("position_tolerance", 0.01);
    if (!node_->has_parameter("EulerAngle_tolerance")) node_->declare_parameter("EulerAngle_tolerance", EulerAngle_tolerance);
    stall_interval_seconds_ = node_->get_parameter("stall_interval_seconds").as_double();
    stall_threshold_ = node_->get_parameter("stall_threshold").as_double();
    rate_hz_ = node_->get_parameter("rate_hz").as_double();
    position_tolerance = node_->get_parameter("position_tolerance").as_double();
    EulerAngle_tolerance = node_->get_parameter("EulerAngle_tolerance").as_double();
    tf_prefix_ = kinova_robotName_ + "_";
    position_tolerance_ = static_cast<float>(position_tolerance);
    EulerAngle_tolerance_ = static_cast<float>(EulerAngle_tolerance);
    std::stringstream ss;
    ss << tf_prefix_ << "link_base";
    link_base_frame_ = ss.str();

    last_nonstall_time_ = node_->now();

    this->action_server_ = rclcpp_action::create_server<ArmPose>(
        node_,
        "tool_pose",
        std::bind(&KinovaPoseActionServer::handle_goal, this, std::placeholders::_1, std::placeholders::_2),
        std::bind(&KinovaPoseActionServer::handle_cancel, this, std::placeholders::_1),
        std::bind(&KinovaPoseActionServer::handle_accepted, this, std::placeholders::_1));
}

KinovaPoseActionServer::~KinovaPoseActionServer() = default;

rclcpp_action::GoalResponse KinovaPoseActionServer::handle_goal(
    const rclcpp_action::GoalUUID &,
    std::shared_ptr<const ArmPose::Goal> goal)
{
    (void)goal;
    return rclcpp_action::GoalResponse::ACCEPT_AND_EXECUTE;
}

rclcpp_action::CancelResponse KinovaPoseActionServer::handle_cancel(
    const std::shared_ptr<GoalHandleArmPose> goal_handle)
{
    (void)goal_handle;
    return rclcpp_action::CancelResponse::ACCEPT;
}

void KinovaPoseActionServer::handle_accepted(const std::shared_ptr<GoalHandleArmPose> goal_handle)
{
    std::thread{std::bind(&KinovaPoseActionServer::execute, this, goal_handle)}.detach();
}

void KinovaPoseActionServer::execute(const std::shared_ptr<GoalHandleArmPose> goal_handle)
{
    const auto goal = goal_handle->get_goal();
    auto feedback = std::make_shared<ArmPose::Feedback>();
    auto result = std::make_shared<ArmPose::Result>();
    feedback->pose.header.frame_id = goal->pose.header.frame_id;
    result->pose.header.frame_id = goal->pose.header.frame_id;

    rclcpp::Time current_time = node_->now();
    KinovaPose current_pose;
    geometry_msgs::msg::PoseStamped local_pose;
    local_pose.header.frame_id = link_base_frame_;

    try {
        if (!tf_buffer_->canTransform(
                link_base_frame_, goal->pose.header.frame_id, tf2::TimePointZero)) {
            RCLCPP_ERROR(logger_, "Could not get transform from %s to %s",
                      link_base_frame_.c_str(), goal->pose.header.frame_id.c_str());
            goal_handle->abort(result);
            return;
        }
        geometry_msgs::msg::PoseStamped goal_in;
        goal_in = goal->pose;
        tf_buffer_->transform(goal_in, local_pose, link_base_frame_);

        arm_comm_.getCartesianPosition(current_pose);
        if (arm_comm_.isStopped()) {
            RCLCPP_INFO(logger_, "Could not complete cartesian action because the arm is 'stopped'.");
            local_pose.pose = current_pose.constructPoseMsg();
            geometry_msgs::msg::PoseStamped ps_out;
            tf_buffer_->transform(local_pose, ps_out, result->pose.header.frame_id);
            result->pose = ps_out;
            goal_handle->abort(result);
            return;
        }

        last_nonstall_time_ = current_time;
        last_nonstall_pose_ = current_pose;

        KinovaPose target(local_pose.pose);
        arm_comm_.setCartesianPosition(target);
        rclcpp::Rate rate(rate_hz_);

        while (rclcpp::ok()) {
            arm_comm_.setCartesianPosition(target);
            if (arm_comm_.isStopped()) {
                result->pose = feedback->pose;
                goal_handle->abort(result);
                return;
            }
            if (goal_handle->is_canceling()) {
                result->pose = feedback->pose;
                arm_comm_.stopAPI();
                arm_comm_.startAPI();
                goal_handle->canceled(result);
                return;
            }
            arm_comm_.getCartesianPosition(current_pose);
            current_time = node_->now();
            local_pose.pose = current_pose.constructPoseMsg();
            tf_buffer_->transform(local_pose, feedback->pose, feedback->pose.header.frame_id);

            if (target.isCloseToOther(current_pose, position_tolerance_, EulerAngle_tolerance_)) {
                result->pose = feedback->pose;
                goal_handle->succeed(result);
                return;
            }
            if (!last_nonstall_pose_.isCloseToOther(current_pose, stall_threshold_, stall_threshold_)) {
                last_nonstall_time_ = current_time;
                last_nonstall_pose_ = current_pose;
            } else if ((current_time - last_nonstall_time_).seconds() > stall_interval_seconds_) {
                result->pose = feedback->pose;
                if (!arm_comm_.isStopped()) {
                    arm_comm_.stopAPI();
                    arm_comm_.startAPI();
                }
                goal_handle->abort(result);
                return;
            }
            rate.sleep();
        }
    } catch (const std::exception &e) {
        result->pose = feedback->pose;
        RCLCPP_ERROR(logger_, "%s", e.what());
        goal_handle->abort(result);
    }
}

}  // namespace kinova
