#include "kinova_driver/kinova_joint_angles_action.h"
#include "kinova_driver/kinova_ros_types.h"

namespace kinova
{

KinovaAnglesActionServer::KinovaAnglesActionServer(KinovaComm &arm_comm, const std::shared_ptr<rclcpp::Node>& parent)
    : node_(parent->create_sub_node("joints_action")),
      parent_node_(parent),
      logger_(node_->get_logger()),
      arm_comm_(arm_comm)
{
    double tolerance = 2.0;
    if (!node_->has_parameter("stall_interval_seconds")) node_->declare_parameter("stall_interval_seconds", 0.5);
    if (!node_->has_parameter("stall_threshold")) node_->declare_parameter("stall_threshold", 1.0);
    if (!node_->has_parameter("rate_hz")) node_->declare_parameter("rate_hz", 10.0);
    if (!node_->has_parameter("tolerance")) node_->declare_parameter("tolerance", 2.0);
    stall_interval_seconds_ = node_->get_parameter("stall_interval_seconds").as_double();
    stall_threshold_ = node_->get_parameter("stall_threshold").as_double();
    rate_hz_ = node_->get_parameter("rate_hz").as_double();
    tolerance = node_->get_parameter("tolerance").as_double();
    tolerance_ = static_cast<float>(tolerance);

    if (!parent_node_->has_parameter("jointSpeedLimitParameter1")) {
      parent_node_->declare_parameter("jointSpeedLimitParameter1", 20.0);
    }
    if (!parent_node_->has_parameter("jointSpeedLimitParameter2")) {
      parent_node_->declare_parameter("jointSpeedLimitParameter2", 20.0);
    }
    jointSpeedLimitJoints123 = parent_node_->get_parameter("jointSpeedLimitParameter1").as_double();
    jointSpeedLimitJoints456 = parent_node_->get_parameter("jointSpeedLimitParameter2").as_double();

    last_nonstall_time_ = node_->now();

    this->action_server_ = rclcpp_action::create_server<ArmJointAngles>(
        node_,
        "joint_angles",
        std::bind(&KinovaAnglesActionServer::handle_goal, this, std::placeholders::_1, std::placeholders::_2),
        std::bind(&KinovaAnglesActionServer::handle_cancel, this, std::placeholders::_1),
        std::bind(&KinovaAnglesActionServer::handle_accepted, this, std::placeholders::_1));
}

KinovaAnglesActionServer::~KinovaAnglesActionServer() = default;

rclcpp_action::GoalResponse KinovaAnglesActionServer::handle_goal(
    const rclcpp_action::GoalUUID &,
    std::shared_ptr<const ArmJointAngles::Goal> goal)
{
    (void)goal;
    return rclcpp_action::GoalResponse::ACCEPT_AND_EXECUTE;
}

rclcpp_action::CancelResponse KinovaAnglesActionServer::handle_cancel(
    const std::shared_ptr<GoalHandle> goal_handle)
{
    (void)goal_handle;
    return rclcpp_action::CancelResponse::ACCEPT;
}

void KinovaAnglesActionServer::handle_accepted(const std::shared_ptr<GoalHandle> goal_handle)
{
    std::thread{std::bind(&KinovaAnglesActionServer::execute, this, goal_handle)}.detach();
}

void KinovaAnglesActionServer::execute(const std::shared_ptr<GoalHandle> goal_handle)
{
    const auto goal = goal_handle->get_goal();
    auto result = std::make_shared<ArmJointAngles::Result>();
    KinovaAngles current_joint_angles;
    rclcpp::Time current_time = node_->now();
    bool action_is_over = false;

    try {
        arm_comm_.getJointAngles(current_joint_angles);
        if (arm_comm_.isStopped()) {
            RCLCPP_INFO(logger_, "Could not complete joint angle action because the arm is 'stopped'.");
            result->angles = current_joint_angles.constructAnglesMsg();
            goal_handle->abort(result);
            return;
        }

        last_nonstall_time_ = current_time;
        last_nonstall_angles_ = current_joint_angles;

        KinovaAngles target(goal->angles);
        arm_comm_.setJointAngles(target, jointSpeedLimitJoints123, jointSpeedLimitJoints456);

        rclcpp::Rate rate(rate_hz_);
        while (!action_is_over && rclcpp::ok()) {
            if (arm_comm_.isStopped()) {
                arm_comm_.getJointAngles(current_joint_angles);
                result->angles = current_joint_angles.constructAnglesMsg();
                goal_handle->abort(result);
                action_is_over = true;
            } else if (goal_handle->is_canceling()) {
                arm_comm_.getJointAngles(current_joint_angles);
                result->angles = current_joint_angles.constructAnglesMsg();
                arm_comm_.stopAPI();
                arm_comm_.startAPI();
                goal_handle->canceled(result);
                action_is_over = true;
            } else {
                arm_comm_.getJointAngles(current_joint_angles);
                current_time = node_->now();
                if (target.isCloseToOther(current_joint_angles, tolerance_)) {
                    result->angles = current_joint_angles.constructAnglesMsg();
                    goal_handle->succeed(result);
                    action_is_over = true;
                } else if (!last_nonstall_angles_.isCloseToOther(current_joint_angles, stall_threshold_)) {
                    last_nonstall_time_ = current_time;
                    last_nonstall_angles_ = current_joint_angles;
                } else if ((current_time - last_nonstall_time_).seconds() > stall_interval_seconds_) {
                    result->angles = current_joint_angles.constructAnglesMsg();
                    if (!arm_comm_.isStopped()) {
                        arm_comm_.stopAPI();
                        arm_comm_.startAPI();
                    }
                    goal_handle->abort(result);
                    action_is_over = true;
                }
            }
            rate.sleep();
        }
    } catch (const std::exception &e) {
        arm_comm_.getJointAngles(current_joint_angles);
        result->angles = current_joint_angles.constructAnglesMsg();
        RCLCPP_ERROR(logger_, "%s", e.what());
        goal_handle->abort(result);
    }

    KinovaPose pose;
    arm_comm_.getCartesianPosition(pose);
    arm_comm_.setCartesianPosition(pose, 0, false);
}

}  // namespace kinova
