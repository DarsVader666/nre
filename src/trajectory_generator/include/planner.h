#ifndef ROS_NODE_H
#define ROS_NODE_H

#include <ros/ros.h>
#include <Eigen/Core>
#include <Eigen/Geometry>
#include <Eigen/Dense>
#include <XmlRpcValue.h>
#include <geometry_msgs/PoseStamped.h>
#include <nav_msgs/Path.h>
#include "trajectory_generator.h"
#include <cmath>
using namespace std;
using namespace Eigen;
#define snap 4;
#define jerk 3;

class TrajectoryGeneratorTool;
class planner
{
private:
    ros::NodeHandle n;
    int dot_num;           // 保存约束点个数
    Eigen::MatrixXd route; // 矩阵保存约束点

    int poly_coeff_num;
    int mode = snap;
    std::vector<int> segment_start_indices_; // 记录每段起始点在全局索引中的位置
    std::vector<double> segment_durations_;  // 每段的时间长度（从 time 中拷贝）

public:
    Eigen::VectorXd time;       // 向量保存轨迹时间
    Eigen::MatrixXd poly_coeff; //   系数矩阵
    planner() : dot_num(0), poly_coeff_num(0), mode(4)
    { // 构造函数；
    }

    // friend class TrajectoryGeneratorTool;   //  友元类
    bool getparam_success()
    {
        return (dot_num > 0 && time.size() > 0);
    }
    void getparam(void); // 获取参数和初始坐标
    Eigen::MatrixXd getcoeff(void);
    Eigen::Vector3d getPosPoly(Eigen::MatrixXd polyCoeff, int k, double t);
    Eigen::Vector3d getVelPoly(Eigen::MatrixXd polyCoeff, int k, double t);
    nav_msgs::Path trajectory_path(void);
    void getSegmentAndTime(int point_idx, int &seg, double &t_in_seg) const;
    // 在planner.h的public部分添加
    Eigen::Vector3d getAccPoly(Eigen::MatrixXd polyCoeff, int k, double t);
    // void tra_publish(void);
};

#endif