#include <algorithm>
#include <chrono>
#include <cmath>
#include <thread>

#include <boost/lexical_cast.hpp>

#include <kinova_driver/joint_trajectory_action_server.h>

using FollowJointTrajectory = control_msgs::action::FollowJointTrajectory;
using namespace kinova;

static bool setsEqual(const std::vector<std::string>& a, const std::vector<std::string>& b)
{
  if (a.size() != b.size()) {
    return false;
  }
  for (size_t i = 0; i < a.size(); ++i) {
    if (std::count(b.begin(), b.end(), a[i]) != 1) {
      return false;
    }
  }
  for (size_t i = 0; i < b.size(); ++i) {
    if (std::count(a.begin(), a.end(), b[i]) != 1) {
      return false;
    }
  }
  return true;
}

JointTrajectoryActionController::JointTrajectoryActionController(
  const rclcpp::Node::SharedPtr& node, std::string& robot_name)
: node_(node),
  has_active_goal_(false),
  first_fb_(true)
{
  std::string robot_type;
  if (!node_->has_parameter("robot_type")) {
    node_->declare_parameter("robot_type", robot_name);
  }
  robot_type = node_->get_parameter("robot_type").as_string();
  if (robot_type.empty()) {
    RCLCPP_ERROR(node_->get_logger(), "Parameter robot_type not set");
  }

  int arm_joint_num = robot_type.size() > 3 ? (robot_type[3] - '0') : 6;
  joint_names_.resize(static_cast<size_t>(arm_joint_num));
  for (uint i = 0; i < joint_names_.size(); i++) {
    joint_names_[i] = robot_name + "_joint_" + boost::lexical_cast<std::string>(i + 1);
  }

  if (!node_->has_parameter("constraints.goal_time")) {
    node_->declare_parameter("constraints.goal_time", 0.0);
  }
  goal_time_constraint_ = node_->get_parameter("constraints.goal_time").as_double();

  for (size_t i = 0; i < joint_names_.size(); ++i) {
    const std::string ns = "constraints." + joint_names_[i];
    if (!node_->has_parameter(ns + ".goal")) {
      node_->declare_parameter(ns + ".goal", -1.0);
    }
    if (!node_->has_parameter(ns + ".trajectory")) {
      node_->declare_parameter(ns + ".trajectory", -1.0);
    }
    goal_constraints_[joint_names_[i]] = node_->get_parameter(ns + ".goal").as_double();
    trajectory_constraints_[joint_names_[i]] = node_->get_parameter(ns + ".trajectory").as_double();
  }

  if (!node_->has_parameter("constraints.stopped_velocity_tolerance")) {
    node_->declare_parameter("constraints.stopped_velocity_tolerance", 0.01);
  }
  stopped_velocity_tolerance_ = node_->get_parameter("constraints.stopped_velocity_tolerance").as_double();

  const std::string cmd_topic = "/" + robot_name + "_driver/trajectory_controller/command";
  const std::string state_topic = "/" + robot_name + "_driver/trajectory_controller/state";
  pub_controller_command_ = node_->create_publisher<trajectory_msgs::msg::JointTrajectory>(cmd_topic, 1);
  sub_controller_state_ = node_->create_subscription<control_msgs::msg::JointTrajectoryControllerState>(
    state_topic, 1,
    std::bind(&JointTrajectoryActionController::controllerStateCB, this, std::placeholders::_1));

  watchdog_timer_ = node_->create_wall_timer(
    std::chrono::seconds(1),
    std::bind(&JointTrajectoryActionController::watchdog, this));

  const std::string action_name = "/" + robot_name + "/follow_joint_trajectory";
  action_server_ = rclcpp_action::create_server<FollowJointTrajectory>(
    node_,
    action_name,
    std::bind(&JointTrajectoryActionController::handle_goal, this, std::placeholders::_1, std::placeholders::_2),
    std::bind(&JointTrajectoryActionController::handle_cancel, this, std::placeholders::_1),
    std::bind(&JointTrajectoryActionController::handle_accepted, this, std::placeholders::_1));

  rclcpp::Time started_waiting = node_->now();
  bool warned_wait = false;
  while (rclcpp::ok() && !last_controller_state_) {
    rclcpp::spin_some(node_);
    if (!warned_wait && (node_->now() - started_waiting).seconds() > 30.0) {
      RCLCPP_WARN(
        node_->get_logger(),
        "Waited 30s for controller state; continuing to wait for feedback on %s", state_topic.c_str());
      warned_wait = true;
    }
    std::this_thread::sleep_for(std::chrono::milliseconds(100));
  }

  RCLCPP_INFO(node_->get_logger(), "FollowJointTrajectory action server ready at %s", action_name.c_str());
}

JointTrajectoryActionController::~JointTrajectoryActionController()
{
  watchdog_timer_.reset();
  sub_controller_state_.reset();
  pub_controller_command_.reset();
}

rclcpp_action::GoalResponse JointTrajectoryActionController::handle_goal(
  const rclcpp_action::GoalUUID&,
  std::shared_ptr<const FollowJointTrajectory::Goal> goal)
{
  (void)goal;
  return rclcpp_action::GoalResponse::ACCEPT_AND_EXECUTE;
}

rclcpp_action::CancelResponse JointTrajectoryActionController::handle_cancel(
  const std::shared_ptr<GoalHandleFJT> goal_handle)
{
  std::lock_guard<std::mutex> lock(goal_mutex_);
  if (has_active_goal_ && active_goal_ && goal_handle == active_goal_) {
    trajectory_msgs::msg::JointTrajectory empty;
    empty.joint_names = joint_names_;
    pub_controller_command_->publish(empty);
    auto result = std::make_shared<FollowJointTrajectory::Result>();
    result->error_code = FollowJointTrajectory::Result::SUCCESSFUL;
    active_goal_->canceled(result);
    has_active_goal_ = false;
  }
  return rclcpp_action::CancelResponse::ACCEPT;
}

void JointTrajectoryActionController::handle_accepted(const std::shared_ptr<GoalHandleFJT> goal_handle)
{
  const auto goal = goal_handle->get_goal();
  if (!setsEqual(joint_names_, goal->trajectory.joint_names)) {
    RCLCPP_ERROR(node_->get_logger(), "Joints on incoming goal don't match our joints");
    auto result = std::make_shared<FollowJointTrajectory::Result>();
    result->error_code = FollowJointTrajectory::Result::INVALID_JOINTS;
    result->error_string = "joint name mismatch";
    goal_handle->abort(result);
    return;
  }

  std::lock_guard<std::mutex> lock(goal_mutex_);
  if (has_active_goal_ && active_goal_) {
    trajectory_msgs::msg::JointTrajectory empty;
    empty.joint_names = joint_names_;
    pub_controller_command_->publish(empty);
    auto result = std::make_shared<FollowJointTrajectory::Result>();
    result->error_code = FollowJointTrajectory::Result::SUCCESSFUL;
    active_goal_->canceled(result);
    has_active_goal_ = false;
  }

  active_goal_ = goal_handle;
  has_active_goal_ = true;
  first_fb_ = true;
  current_traj_ = goal->trajectory;
  pub_controller_command_->publish(current_traj_);
  RCLCPP_INFO(node_->get_logger(), "Accepted FollowJointTrajectory goal");
}

void JointTrajectoryActionController::watchdog()
{
  std::lock_guard<std::mutex> lock(goal_mutex_);
  rclcpp::Time now = node_->now();

  if (!has_active_goal_ || !active_goal_) {
    return;
  }

  bool should_abort = false;
  if (!last_controller_state_) {
    should_abort = true;
    RCLCPP_WARN(node_->get_logger(), "Aborting goal: never received controller state.");
  } else if ((now - rclcpp::Time(last_controller_state_->header.stamp)).seconds() > 5.0) {
    should_abort = true;
    RCLCPP_WARN(node_->get_logger(), "Aborting goal: controller silent > 5s");
  }

  if (should_abort) {
    trajectory_msgs::msg::JointTrajectory empty;
    empty.joint_names = joint_names_;
    pub_controller_command_->publish(empty);
    auto result = std::make_shared<FollowJointTrajectory::Result>();
    result->error_code = FollowJointTrajectory::Result::PATH_TOLERANCE_VIOLATED;
    active_goal_->abort(result);
    has_active_goal_ = false;
  }
}

void JointTrajectoryActionController::controllerStateCB(
  const control_msgs::msg::JointTrajectoryControllerState::SharedPtr msg)
{
  RCLCPP_INFO_ONCE(node_->get_logger(), "Receiving trajectory controller state");
  last_controller_state_ = msg;

  std::lock_guard<std::mutex> lock(goal_mutex_);
  rclcpp::Time now = node_->now();

  if (!has_active_goal_ || !active_goal_) {
    return;
  }
  if (current_traj_.points.empty()) {
    return;
  }

  if (first_fb_) {
    start_time_ = rclcpp::Time(msg->header.stamp);
    first_fb_ = false;
  }

  if ((now - start_time_).seconds() < rclcpp::Duration(current_traj_.points[0].time_from_start).seconds()) {
    return;
  }

  if (!setsEqual(joint_names_, msg->joint_names)) {
    RCLCPP_ERROR_ONCE(node_->get_logger(), "Joint names from controller don't match");
    return;
  }

  const size_t last = current_traj_.points.size() - 1;
  rclcpp::Time end_time = start_time_ + rclcpp::Duration(current_traj_.points[last].time_from_start);

  if (msg->actual.positions.size() < joint_names_.size()) {
    return;
  }

  if ((end_time - now).seconds() < goal_time_constraint_) {
    bool inside_goal_constraints = true;
    for (size_t i = 0; i < joint_names_.size() && inside_goal_constraints; ++i) {
      double abs_error = std::fabs(
        msg->actual.positions[i] - current_traj_.points[last].positions[i]);
      double gc = goal_constraints_[joint_names_[i]];
      if (gc >= 0 && abs_error > gc) {
        inside_goal_constraints = false;
      }
      if (!msg->desired.velocities.empty() && i < msg->desired.velocities.size()) {
        if (std::fabs(msg->desired.velocities[i]) < 1e-6) {
          if (std::fabs(msg->actual.velocities[i]) > stopped_velocity_tolerance_) {
            inside_goal_constraints = false;
          }
        }
      }
    }
    if (inside_goal_constraints) {
      auto result = std::make_shared<FollowJointTrajectory::Result>();
      result->error_code = FollowJointTrajectory::Result::SUCCESSFUL;
      active_goal_->succeed(result);
      has_active_goal_ = false;
      first_fb_ = true;
    } else if ((now - end_time).seconds() < goal_time_constraint_) {
      /* still within grace */
    } else {
      RCLCPP_WARN(node_->get_logger(), "Aborting: outside goal constraints");
      auto result = std::make_shared<FollowJointTrajectory::Result>();
      result->error_code = FollowJointTrajectory::Result::GOAL_TOLERANCE_VIOLATED;
      active_goal_->abort(result);
      has_active_goal_ = false;
    }
  }
}

int main(int argc, char** argv)
{
  rclcpp::init(argc, argv);
  auto node = std::make_shared<rclcpp::Node>(
    "follow_joint_trajectory_action_server",
    rclcpp::NodeOptions().automatically_declare_parameters_from_overrides(true));

  std::string robot_name;
  if ((argc <= 1) || (argv[argc - 1] == NULL)) {
    std::cerr << "No kinova_robot_name provided in the argument!" << std::endl;
    return -1;
  }
  robot_name = argv[argc - 1];

  rclcpp::executors::MultiThreadedExecutor exec(rclcpp::ExecutorOptions(), 2);
  kinova::JointTrajectoryActionController jtac(node, robot_name);
  exec.add_node(node);
  exec.spin();
  rclcpp::shutdown();
  return 0;
}
