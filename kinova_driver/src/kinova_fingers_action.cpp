#include "kinova_driver/kinova_fingers_action.h"
#include "kinova_driver/kinova_ros_types.h"

namespace kinova
{

KinovaFingersActionServer::KinovaFingersActionServer(KinovaComm &arm_comm, const std::shared_ptr<rclcpp::Node>& parent)
    : node_(parent->create_sub_node("fingers_action")),
      logger_(node_->get_logger()),
      arm_comm_(arm_comm)
{
    double tolerance = 6400.0;
    if (!node_->has_parameter("stall_interval_seconds")) node_->declare_parameter("stall_interval_seconds", 0.5);
    if (!node_->has_parameter("stall_threshold")) node_->declare_parameter("stall_threshold", 1.0);
    if (!node_->has_parameter("rate_hz")) node_->declare_parameter("rate_hz", 10.0);
    if (!node_->has_parameter("tolerance")) node_->declare_parameter("tolerance", 6400.0*0.01);
    stall_interval_seconds_ = node_->get_parameter("stall_interval_seconds").as_double();
    stall_threshold_ = node_->get_parameter("stall_threshold").as_double();
    rate_hz_ = node_->get_parameter("rate_hz").as_double();
    tolerance = node_->get_parameter("tolerance").as_double();
    tolerance_ = static_cast<float>(tolerance);

    last_nonstall_time_ = node_->now();

    this->action_server_ = rclcpp_action::create_server<SetFingersPosition>(
        node_,
        "finger_positions",
        std::bind(&KinovaFingersActionServer::handle_goal, this, std::placeholders::_1, std::placeholders::_2),
        std::bind(&KinovaFingersActionServer::handle_cancel, this, std::placeholders::_1),
        std::bind(&KinovaFingersActionServer::handle_accepted, this, std::placeholders::_1));
}

KinovaFingersActionServer::~KinovaFingersActionServer() = default;

rclcpp_action::GoalResponse KinovaFingersActionServer::handle_goal(
    const rclcpp_action::GoalUUID &,
    std::shared_ptr<const SetFingersPosition::Goal> goal)
{
    (void)goal;
    return rclcpp_action::GoalResponse::ACCEPT_AND_EXECUTE;
}

rclcpp_action::CancelResponse KinovaFingersActionServer::handle_cancel(
    const std::shared_ptr<GoalHandle> goal_handle)
{
    (void)goal_handle;
    return rclcpp_action::CancelResponse::ACCEPT;
}

void KinovaFingersActionServer::handle_accepted(const std::shared_ptr<GoalHandle> goal_handle)
{
    std::thread{std::bind(&KinovaFingersActionServer::execute, this, goal_handle)}.detach();
}

void KinovaFingersActionServer::execute(const std::shared_ptr<GoalHandle> goal_handle)
{
    const auto goal = goal_handle->get_goal();
    auto result = std::make_shared<SetFingersPosition::Result>();
    FingerAngles current_finger_positions;
    rclcpp::Time current_time = node_->now();

    if ((arm_comm_.numFingers() < 3) && (goal->fingers.finger3 != 0.0)) {
        RCLCPP_WARN(logger_, "Third finger command non-zero on 2-finger gripper; may delay results.");
    }

    try {
        arm_comm_.getFingerPositions(current_finger_positions);
        if (arm_comm_.isStopped()) {
            RCLCPP_INFO(logger_, "Could not complete finger action because the arm is stopped");
            result->fingers = current_finger_positions.constructFingersMsg();
            goal_handle->abort(result);
            return;
        }

        last_nonstall_time_ = current_time;
        last_nonstall_finger_positions_ = current_finger_positions;

        FingerAngles target(goal->fingers);
        arm_comm_.setFingerPositions(target);

        rclcpp::Rate rate(rate_hz_);
        while (rclcpp::ok()) {
            if (arm_comm_.isStopped()) {
                arm_comm_.getFingerPositions(current_finger_positions);
                result->fingers = current_finger_positions.constructFingersMsg();
                goal_handle->abort(result);
                return;
            }
            if (goal_handle->is_canceling()) {
                arm_comm_.getFingerPositions(current_finger_positions);
                result->fingers = current_finger_positions.constructFingersMsg();
                arm_comm_.stopAPI();
                arm_comm_.startAPI();
                goal_handle->canceled(result);
                return;
            }

            arm_comm_.getFingerPositions(current_finger_positions);
            current_time = node_->now();
            if (target.isCloseToOther(current_finger_positions, tolerance_)) {
                result->fingers = current_finger_positions.constructFingersMsg();
                goal_handle->succeed(result);
                return;
            }
            if (!last_nonstall_finger_positions_.isCloseToOther(current_finger_positions, stall_threshold_)) {
                last_nonstall_time_ = current_time;
                last_nonstall_finger_positions_ = current_finger_positions;
            } else if ((current_time - last_nonstall_time_).seconds() > stall_interval_seconds_) {
                result->fingers = current_finger_positions.constructFingersMsg();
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
        arm_comm_.getFingerPositions(current_finger_positions);
        result->fingers = current_finger_positions.constructFingersMsg();
        RCLCPP_ERROR(logger_, "%s", e.what());
        goal_handle->abort(result);
    }
}

}  // namespace kinova
