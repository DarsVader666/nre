#ifndef PLANNER_H
#define PLANNER_H

#include <rclcpp/rclcpp.hpp>
#include <Eigen/Core>
#include <Eigen/Geometry>
#include <Eigen/Dense>
#include <geometry_msgs/msg/pose_stamped.hpp>
#include <nav_msgs/msg/path.hpp>
#include "trajectory_generator.h"
#include <cmath>
#include <vector>

#define snap 4
#define jerk 3

class TrajectoryGeneratorTool;

class planner
{
private:
    std::shared_ptr<rclcpp::Node> node_;  // ROS2节点指针
    int dot_num;           
    Eigen::MatrixXd route; 
    int poly_coeff_num;
    int mode = snap;
    std::vector<int> segment_start_indices_;
    std::vector<double> segment_durations_;

public:
    Eigen::VectorXd time;       
    Eigen::MatrixXd poly_coeff; 
    
    // 构造函数：接受节点指针
    planner(std::shared_ptr<rclcpp::Node> node = nullptr) 
        : node_(node), dot_num(0), poly_coeff_num(0), mode(4) {}

    // 设置节点（如果构造时没有提供）
    void setNode(std::shared_ptr<rclcpp::Node> node) { 
        node_ = node; 
    }

    bool getparam_success() {
        return (dot_num > 0 && time.size() > 0);
    }
    
    void getparam();
    Eigen::MatrixXd getcoeff();
    Eigen::Vector3d getPosPoly(Eigen::MatrixXd polyCoeff, int k, double t);
    Eigen::Vector3d getVelPoly(Eigen::MatrixXd polyCoeff, int k, double t);
    Eigen::Vector3d getAccPoly(Eigen::MatrixXd polyCoeff, int k, double t);
    nav_msgs::msg::Path trajectory_path();
    void getSegmentAndTime(int point_idx, int &seg, double &t_in_seg) const;
};

#endif // PLANNER_H