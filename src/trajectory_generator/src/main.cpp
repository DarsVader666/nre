#include"trajectory_generator/control.h"
int main(int argc, char **argv)
{
    rclcpp::init(argc, argv);
    RCLCPP_INFO(rclcpp::get_logger("main"), "========================================");
    RCLCPP_INFO(rclcpp::get_logger("main"), " ROS2 OFFBOARD Control Node (MAVROS2)  ");
    RCLCPP_INFO(rclcpp::get_logger("main"), "========================================");

    auto control_node = std::make_shared<control>();

    try
    {
        control_node->initialize();
    }
    catch (const std::exception &e)
    {
        RCLCPP_ERROR(rclcpp::get_logger("main"), "Failed to initialize MPC!");
        return -1;
    }

    auto planner_obj = std::make_shared<planner>(control_node);
    planner_obj->getparam();

    if (!planner_obj->getparam_success())
    {
        RCLCPP_ERROR(rclcpp::get_logger("main"), "Failed to load waypoints!");
        return -1;
    }

    planner_obj->poly_coeff = planner_obj->getcoeff();
    auto trajectory = planner_obj->trajectory_path();

    if (trajectory.poses.empty())
    {
        RCLCPP_ERROR(rclcpp::get_logger("main"), "Failed to generate trajectory!");
        return -1;
    }

    RCLCPP_INFO(rclcpp::get_logger("main"), "✓ Trajectory generated: %lu points",
                trajectory.poses.size());

    control_node->setPlanner(planner_obj);
    control_node->setTrajectory(trajectory);

    if (!control_node->waitForConnection())
    {
        RCLCPP_ERROR(rclcpp::get_logger("main"), "MAVROS connection failed!");
        return -1;
    }

    if (!control_node->setOffboardAndArm())
    {
        RCLCPP_ERROR(rclcpp::get_logger("main"), "Failed to arm!");
        return -1;
    }

    control_node->px4_follow_nmpc();

    RCLCPP_INFO(rclcpp::get_logger("main"), "Mission completed, shutting down");
    rclcpp::shutdown();
    return 0;
}
