#include "trajectory_generator/planner.h"
#include "trajectory_generator/trajectory_generator.h"
#include <iostream>

using namespace std;

void planner::getparam()
{
    if (!node_) {
        RCLCPP_ERROR(rclcpp::get_logger("planner"), "Node not set!");
        return;
    }

    dot_num = 0;
    
    // ROS2参数声明和获取
    try {
        // 声明参数（如果不存在则创建）
        if (!node_->has_parameter("pose")) {
            node_->declare_parameter("pose", std::vector<double>{});
        }
        if (!node_->has_parameter("ts")) {
            node_->declare_parameter("ts", std::vector<double>{});
        }
        
        // 获取参数
        std::vector<double> pose_list;
        std::vector<double> time_list;
        
        node_->get_parameter("pose", pose_list);
        node_->get_parameter("ts", time_list);
        
        if (pose_list.empty()) {
            RCLCPP_ERROR(node_->get_logger(), "Failed to load 'pose' parameter!");
            return;
        }
        
        if (time_list.empty()) {
            RCLCPP_ERROR(node_->get_logger(), "Failed to load 'ts' parameter!");
            return;
        }
        
        dot_num = pose_list.size() / 3;
        RCLCPP_INFO(node_->get_logger(), "Number of waypoints: %d", dot_num);
        
        // 填充route矩阵
        route.resize(dot_num, 3);
        for (size_t i = 0; i < pose_list.size(); i++) {
            route(i % dot_num, i / dot_num) = pose_list[i];
        }
        
        cout << "Route waypoints:" << endl << route << endl;
        
        // 填充time向量
        time.resize(time_list.size());
        for (size_t i = 0; i < time_list.size(); i++) {
            time(i) = time_list[i];
        }
        
        cout << "Time allocation: " << time.transpose() << endl;
    }
    catch (const rclcpp::exceptions::ParameterNotDeclaredException& e) {
        RCLCPP_ERROR(node_->get_logger(), "Parameter not declared: %s", e.what());
    }
    catch (const std::exception& e) {
        RCLCPP_ERROR(node_->get_logger(), "Error loading parameters: %s", e.what());
    }
}

Eigen::MatrixXd planner::getcoeff()
{
    Eigen::MatrixXd polycoeff;
    Eigen::MatrixXd vel = Eigen::MatrixXd::Zero(2, 3);
    Eigen::MatrixXd acc = Eigen::MatrixXd::Zero(2, 3);
    TrajectoryGeneratorTool generator;
    
    polycoeff = generator.SolveQPClosedForm(mode, route, vel, acc, time);
    
    if (node_) {
        RCLCPP_INFO(node_->get_logger(), 
                   "Polynomial coefficients calculated. Size: %ld x %ld", 
                   polycoeff.rows(), polycoeff.cols());
    }
    
    return polycoeff;
}

Eigen::Vector3d planner::getPosPoly(Eigen::MatrixXd polyCoeff, int k, double t) 
{
    Eigen::Vector3d pt = Eigen::Vector3d::Zero();
    
    if (polyCoeff.rows() == 0) {
        if (node_) {
            RCLCPP_WARN(node_->get_logger(), "Poly coefficient matrix is empty!");
        }
        return pt;
    }
    
    poly_coeff_num = 2 * mode;

    for (int dim = 0; dim < 3; dim++) 
    {
        Eigen::VectorXd coeff = polyCoeff.row(k).segment(dim * poly_coeff_num, poly_coeff_num);
        Eigen::VectorXd times = Eigen::VectorXd::Zero(poly_coeff_num);
        
        for (int j = 0; j < poly_coeff_num; j++) {
            if (j == 0)
                times(j) = 1.0;
            else
                times(j) = pow(t, j);
        }
        
        double temp_pose = 0.0;
        for (int i = 0; i < times.rows(); ++i) {
            temp_pose += coeff(i) * times(times.rows() - i - 1);
        }
        pt(dim) = temp_pose;
    }

    return pt;
}

Eigen::Vector3d planner::getVelPoly(Eigen::MatrixXd polyCoeff, int k, double t)
{
    Eigen::Vector3d vel = Eigen::Vector3d::Zero();
    int poly_num = 2 * mode;
    
    for (int dim = 0; dim < 3; dim++) {
        Eigen::VectorXd coeff = polyCoeff.row(k).segment(dim * poly_num, poly_num);
        double v = 0.0;
        for (int i = 1; i < poly_num; i++) {
            v += i * coeff(poly_num - 1 - i) * pow(t, i - 1);
        }
        vel(dim) = v;
    }
    return vel;
}

Eigen::Vector3d planner::getAccPoly(Eigen::MatrixXd polyCoeff, int k, double t)
{
    Eigen::Vector3d acc = Eigen::Vector3d::Zero();
    int poly_num = 2 * mode;
    
    for (int dim = 0; dim < 3; dim++) {
        Eigen::VectorXd coeff = polyCoeff.row(k).segment(dim * poly_num, poly_num);
        double a = 0.0;
        
        for (int i = 2; i < poly_num; i++) {
            a += i * (i - 1) * coeff(poly_num - 1 - i) * pow(t, i - 2);
        }
        acc(dim) = a;
    }
    
    return acc;
}

nav_msgs::msg::Path planner::trajectory_path()
{
    nav_msgs::msg::Path trajectory;
    
    if (poly_coeff.rows() == 0) {
        if (node_) {
            RCLCPP_ERROR(node_->get_logger(), "Poly coefficient is empty!");
        }
        return trajectory;
    }
    
    if (time.size() == 0) {
        if (node_) {
            RCLCPP_ERROR(node_->get_logger(), "Time vector is empty!");
        }
        return trajectory;
    }
    
    geometry_msgs::msg::PoseStamped pt;
    Eigen::Vector3d pos;
    
    trajectory.header.frame_id = "map";
    if (node_) {
        trajectory.header.stamp = node_->get_clock()->now();
    }
    pt.header.frame_id = "map";

    for (int i = 0; i < time.size(); i++) {
        for (double t = 0.0; t < time(i); t += 0.01) {
            pos = getPosPoly(poly_coeff, i, t);
            pt.pose.position.x = pos(0);
            pt.pose.position.y = pos(1);
            pt.pose.position.z = pos(2);
            pt.pose.orientation.w = 1.0;
            trajectory.poses.push_back(pt);
        }
    }
    
    if (node_) {
        RCLCPP_INFO(node_->get_logger(), 
                   "Trajectory path generated with %lu points", 
                   trajectory.poses.size());
    }
    
    return trajectory;
}