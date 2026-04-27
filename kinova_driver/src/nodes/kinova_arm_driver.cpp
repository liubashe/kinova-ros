#include "kinova_driver/kinova_api.h"
#include "kinova_driver/kinova_arm.h"
#include "kinova_driver/kinova_tool_pose_action.h"
#include "kinova_driver/kinova_joint_angles_action.h"
#include "kinova_driver/kinova_fingers_action.h"
#include "kinova_driver/kinova_joint_trajectory_controller.h"
#include <rclcpp/rclcpp.hpp>
#include <memory>
#include <chrono>
#include <thread>

int main(int argc, char **argv)
{
    rclcpp::init(argc, argv);
    boost::recursive_mutex api_mutex;

    bool is_first_init = true;
    std::string kinova_robotType = "";
    std::string kinova_robotName = "";

    if ( (argc <= 1) || (argv[argc-1] == NULL) ) {
        std::cerr << "No kinova_robotType provided in the argument!" << std::endl;
        return -1;
    }
    kinova_robotType = argv[argc-1];

    auto node = std::make_shared<rclcpp::Node>(
        "kinova_arm_driver",
        rclcpp::NodeOptions().automatically_declare_parameters_from_overrides(true));

    RCLCPP_INFO(node->get_logger(), "kinova_robotType is %s.", kinova_robotType.c_str());
    if (!node->has_parameter("robot_name")) {
      node->declare_parameter("robot_name", kinova_robotType);
    }
    kinova_robotName = node->get_parameter("robot_name").as_string();
    RCLCPP_INFO(node->get_logger(), "kinova_robotName is %s.", kinova_robotName.c_str());

    rclcpp::executors::MultiThreadedExecutor executor;

    while (rclcpp::ok()) {
        try {
            kinova::KinovaComm comm(node, api_mutex, is_first_init, kinova_robotType);
            kinova::KinovaArm kinova_arm(comm, node, kinova_robotType, kinova_robotName);
            kinova::KinovaPoseActionServer pose_server(comm, node, kinova_robotType, kinova_robotName);
            kinova::KinovaAnglesActionServer angles_server(comm, node);
            kinova::KinovaFingersActionServer fingers_server(comm, node);
            kinova::JointTrajectoryController joint_trajectory_controller(comm, node);

            executor.add_node(node);
            executor.spin();
        }
        catch(const std::exception& e) {
            RCLCPP_ERROR(rclcpp::get_logger("kinova_arm_driver"), "%s", e.what());
            kinova::KinovaAPI api;
            boost::recursive_mutex::scoped_lock lock(api_mutex);
            api.closeAPI();
            std::this_thread::sleep_for(std::chrono::seconds(1));
        }
        is_first_init = false;
    }
    rclcpp::shutdown();
    return 0;
}
