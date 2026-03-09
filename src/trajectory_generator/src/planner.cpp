#include <ros/ros.h>
#include "planner.h"
#include "trajectory_generator.h"

using namespace std;

/*
 * 获取配置文件参数
 */
void planner::getparam(void)
{
    dot_num = 0;
    XmlRpc::XmlRpcValue param_list;
    XmlRpc::XmlRpcValue time_list;
    
    // 检查参数是否存在
    if(!n.getParam("pose", param_list)) {
        ROS_ERROR("Failed to load parameter 'pose'. Check your yaml file!");
        ROS_ERROR("Make sure to: rosparam load your_waypoints.yaml");
        return;
    }
    
    if(!n.getParam("ts", time_list)) {
        ROS_ERROR("Failed to load parameter 'ts'. Check your yaml file!");
        return;
    }
    
    dot_num = param_list.size() / 3;
    ROS_INFO("Number of waypoints: %d", dot_num);
    
    route.resize(dot_num, 3);
    for(int i = 0; i < param_list.size(); i++)
    {
        XmlRpc::XmlRpcValue value = param_list[i];
        route(i % dot_num, i / dot_num) = double(value);
    }
    
    cout << "Route waypoints:" << endl << route << endl;
    
    time.resize(time_list.size());
    for(int i = 0; i < time_list.size(); i++)
    {
        XmlRpc::XmlRpcValue value = time_list[i];
        time(i) = double(value);
    }
    
    cout << "Time allocation: " << time.transpose() << endl;
}

/*
 * 计算多项式系数
 */
Eigen::MatrixXd planner::getcoeff(void)
{
    Eigen::MatrixXd polycoeff;
    Eigen::MatrixXd vel = Eigen::MatrixXd::Zero(2, 3);
    Eigen::MatrixXd acc = Eigen::MatrixXd::Zero(2, 3);
    TrajectoryGeneratorTool generator;
    
    polycoeff = generator.SolveQPClosedForm(mode, route, vel, acc, time);
    
    ROS_INFO("Polynomial coefficients calculated. Size: %ld x %ld", 
             polycoeff.rows(), polycoeff.cols());
    
    return polycoeff;
}

/*
 * 获取k段轨迹在t时刻的位置
 */
Eigen::Vector3d planner::getPosPoly(Eigen::MatrixXd polyCoeff, int k, double t) 
{
    Eigen::Vector3d pt = Eigen::Vector3d::Zero();
    
    if(polyCoeff.rows() == 0) {
        ROS_WARN("Poly coefficient matrix is empty!");
        return pt;
    }
    
    poly_coeff_num = 2 * mode;

    for(int dim = 0; dim < 3; dim++) 
    {
        Eigen::VectorXd coeff;
        coeff.resize(poly_coeff_num);
        
        coeff = (polyCoeff.row(k)).segment(dim * poly_coeff_num, poly_coeff_num);
        Eigen::VectorXd times = Eigen::VectorXd::Zero(poly_coeff_num);
        
        for(int j = 0; j < poly_coeff_num; j++)
            if(j == 0)
                times(j) = 1.0;
            else
                times(j) = pow(t, j);
        
        double temp_pose = 0.0;
        for(int i = 0; i < times.rows(); ++i) 
        {
            temp_pose = temp_pose + coeff(i) * times(times.rows() - i - 1);
        }
        pt(dim) = temp_pose;
    }

    return pt;
}

/*
 * 生成完整轨迹路径
 */
nav_msgs::Path planner::trajectory_path(void)
{
    nav_msgs::Path trajectory;
    
    if(poly_coeff.rows() == 0) {
        ROS_ERROR("Poly coefficient is empty! Cannot generate path!");
        return trajectory;
    }
    
    if(time.size() == 0) {
        ROS_ERROR("Time vector is empty! Cannot generate path!");
        return trajectory;
    }
    
    geometry_msgs::PoseStamped pt;
    Eigen::Vector3d pos;
    
    trajectory.header.frame_id = "map";
    trajectory.header.stamp = ros::Time::now();
    pt.header.frame_id = "map";

    // 生成轨迹点（使用0.01秒间隔，更密集）
    for(int i = 0; i < time.size(); i++) 
    {
        for(double t = 0.0; t < time(i); t += 0.01)  // 10ms间隔
        {
            pos = getPosPoly(poly_coeff, i, t);
            pt.pose.position.x = pos(0);
            pt.pose.position.y = pos(1);
            pt.pose.position.z = pos(2);
            pt.pose.orientation.w = 1.0;  // 防止四元数非法
            trajectory.poses.push_back(pt);
        }
    }
    
    ROS_INFO("Trajectory path generated with %lu points", trajectory.poses.size());
    return trajectory;
}
Eigen::Vector3d planner::getVelPoly(Eigen::MatrixXd polyCoeff, int k, double t)
{
    Eigen::Vector3d vel = Eigen::Vector3d::Zero();
    int poly_num = 2 * mode;
    for (int dim = 0; dim < 3; dim++) {
        Eigen::VectorXd coeff = polyCoeff.row(k).segment(dim * poly_num, poly_num);
        double v = 0.0;
        for (int i = 1; i < poly_num; i++) {
            v += i * coeff(poly_num-1-i) * pow(t, i-1);
        }
        vel(dim) = v;
    }
    return vel;
}
// 在planner.cpp末尾添加
Eigen::Vector3d planner::getAccPoly(Eigen::MatrixXd polyCoeff, int k, double t)
{
    Eigen::Vector3d acc = Eigen::Vector3d::Zero();
    int poly_num = 2 * mode;
    
    for (int dim = 0; dim < 3; dim++) {
        Eigen::VectorXd coeff = polyCoeff.row(k).segment(dim * poly_num, poly_num);
        double a = 0.0;
        
        // 二阶导数：a(t) = 2*c2 + 6*c3*t + 12*c4*t^2 + ...
        for (int i = 2; i < poly_num; i++) {
            a += i * (i-1) * coeff(poly_num-1-i) * pow(t, i-2);
        }
        acc(dim) = a;
    }
    
    return acc;
}