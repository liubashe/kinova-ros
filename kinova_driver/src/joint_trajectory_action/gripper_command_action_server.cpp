#include <chrono>
#include <thread>

#include <boost/lexical_cast.hpp>

#include <kinova_driver/gripper_command_action_server.h>

using GripperCommand = control_msgs::action::GripperCommand;
using SetFingersPosition = kinova_msgs::action::SetFingersPosition;
using namespace kinova;

GripperCommandActionController::GripperCommandActionController(
  const rclcpp::Node::SharedPtr& node, std::string& robot_name)
: node_(node),
  has_active_goal_(false)
{
  const std::string gc_name = "/" + robot_name + "_gripper/gripper_command";
  const std::string finger_action = "/" + robot_name + "_driver/fingers_action/finger_positions";

  action_client_set_finger_ = rclcpp_action::create_client<SetFingersPosition>(node_, finger_action);

  if (!node_->has_parameter("gripper_command_goal_constraint_")) {
    node_->declare_parameter("gripper_command_goal_constraint_", 0.01);
  }
  if (!node_->has_parameter("finger_max_turn_")) {
    node_->declare_parameter("finger_max_turn_", 6400.0);
  }
  if (!node_->has_parameter("finger_conv_ratio_")) {
    node_->declare_parameter("finger_conv_ratio_", 1.4 / 6400.0);
  }
  gripper_command_goal_constraint_ = node_->get_parameter("gripper_command_goal_constraint_").as_double();
  finger_max_turn_ = node_->get_parameter("finger_max_turn_").as_double();
  finger_conv_ratio_ = node_->get_parameter("finger_conv_ratio_").as_double();

  gripper_joint_num_ = 3;
  gripper_joint_names_.resize(static_cast<size_t>(gripper_joint_num_));
  for (int i = 0; i < gripper_joint_num_; i++) {
    gripper_joint_names_[static_cast<size_t>(i)] =
      "joint_finger_" + boost::lexical_cast<std::string>(i + 1);
  }

  const std::string finger_topic = "/" + robot_name + "_driver/out/finger_position";
  sub_fingers_state_ = node_->create_subscription<kinova_msgs::msg::FingerPosition>(
    finger_topic, 1,
    std::bind(&GripperCommandActionController::controllerStateCB, this, std::placeholders::_1));

  action_server_gripper_command_ = rclcpp_action::create_server<GripperCommand>(
    node_,
    gc_name,
    std::bind(&GripperCommandActionController::handle_goal, this, std::placeholders::_1, std::placeholders::_2),
    std::bind(&GripperCommandActionController::handle_cancel, this, std::placeholders::_1),
    std::bind(&GripperCommandActionController::handle_accepted, this, std::placeholders::_1));

  rclcpp::Time started_waiting = node_->now();
  while (rclcpp::ok() && !last_finger_state_) {
    rclcpp::spin_some(node_);
    if ((node_->now() - started_waiting).seconds() > 30.0) {
      RCLCPP_WARN(node_->get_logger(), "Still waiting for finger state on %s", finger_topic.c_str());
      started_waiting = node_->now();
    }
    std::this_thread::sleep_for(std::chrono::milliseconds(100));
  }

  if (!action_client_set_finger_->wait_for_action_server(std::chrono::seconds(30))) {
    RCLCPP_ERROR(node_->get_logger(), "Finger position action server not available");
  }

  RCLCPP_INFO(node_->get_logger(), "Gripper command action server ready at %s", gc_name.c_str());
}

GripperCommandActionController::~GripperCommandActionController()
{
  sub_fingers_state_.reset();
}

rclcpp_action::GoalResponse GripperCommandActionController::handle_goal(
  const rclcpp_action::GoalUUID&,
  std::shared_ptr<const GripperCommand::Goal> goal)
{
  (void)goal;
  return rclcpp_action::GoalResponse::ACCEPT_AND_EXECUTE;
}

rclcpp_action::CancelResponse GripperCommandActionController::handle_cancel(
  const std::shared_ptr<GoalHandleGC> goal_handle)
{
  std::lock_guard<std::mutex> lock(goal_mutex_);
  if (has_active_goal_ && active_goal_ && goal_handle == active_goal_) {
    auto result = std::make_shared<GripperCommand::Result>();
    active_goal_->canceled(result);
    has_active_goal_ = false;
  }
  return rclcpp_action::CancelResponse::ACCEPT;
}

void GripperCommandActionController::handle_accepted(const std::shared_ptr<GoalHandleGC> goal_handle)
{
  std::lock_guard<std::mutex> lock(goal_mutex_);
  if (has_active_goal_ && active_goal_) {
    auto result = std::make_shared<GripperCommand::Result>();
    active_goal_->canceled(result);
    has_active_goal_ = false;
  }

  active_goal_ = goal_handle;
  has_active_goal_ = true;

  const auto goal = goal_handle->get_goal();
  double gripper_gap = goal->command.position;

  auto fib_goal = SetFingersPosition::Goal();
  fib_goal.fingers.finger1 = std::min(finger_max_turn_, gripper_gap / finger_conv_ratio_);
  fib_goal.fingers.finger2 = std::min(finger_max_turn_, gripper_gap / finger_conv_ratio_);
  if (gripper_joint_num_ == 3) {
    fib_goal.fingers.finger3 = std::min(finger_max_turn_, gripper_gap / finger_conv_ratio_);
  } else {
    fib_goal.fingers.finger3 = 0.0;
  }

  if (action_client_set_finger_->action_server_is_ready()) {
    action_client_set_finger_->async_send_goal(fib_goal);
  }

  RCLCPP_INFO(node_->get_logger(), "Gripper goal accepted (finger command sent)");
}

void GripperCommandActionController::controllerStateCB(const kinova_msgs::msg::FingerPosition::SharedPtr msg)
{
  RCLCPP_INFO_ONCE(node_->get_logger(), "Receiving finger position state");
  last_finger_state_ = msg;

  std::lock_guard<std::mutex> lock(goal_mutex_);
  if (!has_active_goal_ || !active_goal_) {
    return;
  }

  const auto g = active_goal_->get_goal();
  double abs_error1 = std::fabs(g->command.position - msg->finger1 * finger_conv_ratio_);
  double abs_error2 = std::fabs(g->command.position - msg->finger2 * finger_conv_ratio_);
  double abs_error3 = std::fabs(g->command.position - msg->finger3 * finger_conv_ratio_);

  if (abs_error1 < gripper_command_goal_constraint_ && abs_error2 < gripper_command_goal_constraint_ &&
      abs_error3 < gripper_command_goal_constraint_)
  {
    auto result = std::make_shared<GripperCommand::Result>();
    result->position = g->command.position;
    result->reached_goal = true;
    active_goal_->succeed(result);
    has_active_goal_ = false;
  }
}

int main(int argc, char** argv)
{
  rclcpp::init(argc, argv);
  auto node = std::make_shared<rclcpp::Node>(
    "gripper_command_action_server",
    rclcpp::NodeOptions().automatically_declare_parameters_from_overrides(true));

  std::string robot_name;
  if ((argc <= 1) || (argv[argc - 1] == NULL)) {
    std::cerr << "No kinova_robot_name provided in the argument!" << std::endl;
    return -1;
  }
  robot_name = argv[argc - 1];

  rclcpp::executors::MultiThreadedExecutor exec(rclcpp::ExecutorOptions(), 2);
  kinova::GripperCommandActionController gcac(node, robot_name);
  exec.add_node(node);
  exec.spin();
  rclcpp::shutdown();
  return 0;
}
