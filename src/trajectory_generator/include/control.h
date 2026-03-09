#ifndef CONTROL_H
#define CONTROL_H

#include <ros/ros.h>
#include <Eigen/Eigen>
#include <geometry_msgs/PoseStamped.h>
#include <geometry_msgs/TwistStamped.h>
#include <mavros_msgs/AttitudeTarget.h>
#include <mavros_msgs/ActuatorControl.h>
#include <mavros_msgs/CommandBool.h>
#include <mavros_msgs/SetMode.h>
#include <mavros_msgs/State.h>
#include <nav_msgs/Path.h>
#include <sensor_msgs/Imu.h>
#include "model_predictive_control.h"
#include "planner.h"
#include <geometry_msgs/PointStamped.h>
// 误差结构体
struct XYZ
{
    double x;
    double y;
    double z;
};

class control
{
private:
    ros::NodeHandle nh;

    // ========== 服务客户端 ==========
    ros::ServiceClient arming_client;
    ros::ServiceClient set_mode_client;

    // ========== 发布者 ==========
    ros::Publisher local_pos_pub;  // 位置控制
    ros::Publisher local_vel_pub;  // 速度控制
    ros::Publisher attitude_pub;   // 姿态控制（NMPC用）
    ros::Publisher realpath_pub;   // 实际轨迹
    ros::Publisher target_pub;     // 目标轨迹
    ros::Publisher real_vel_pub;   // 实际速度
    ros::Publisher target_vel_pub; // 目标速度
    ros::Publisher pos_err_pub;
    // 在 class control 内部添加
    ros::Publisher fcu_debug_pub;

    // ========== 订阅者 ==========
    ros::Subscriber state_sub;
    ros::Subscriber pose_sub;
    ros::Subscriber imu_sub;
    ros::Subscriber path_sub;
    ros::Subscriber vel_sub;

    // ========== 控制器 ==========
    MPCController *mpc_; // NMPC控制器（指针）

    // ========== PID参数 ==========
    double kp;
    XYZ curr_error;
    geometry_msgs::TwistStamped vel;

    // ========== Planner指针（用于获取解析速度）==========
    planner *planner_ptr_;

    ros::Subscriber actuator_control_sub_;
    void actuatorControlCallback(const mavros_msgs::ActuatorControl::ConstPtr &msg);

public:
    control();
    ~control();

    // 模式和解锁
    mavros_msgs::SetMode offb_set_mode;
    mavros_msgs::CommandBool arm_cmd;
    bool mode_set(void);

    // 初始化
    void px4_init(void);
    void planpath_sub(void);

    // 设置planner指针（关键！）
    void setPlanner(planner *ptr) { planner_ptr_ = ptr; }

    // 轨迹跟踪
    void px4_follow_pid(void);  // PID跟踪
    void px4_follow_nmpc(void); // NMPC跟踪（改进版）

    // 主控制函数
    void px4_control(void);

    // PID控制器
    geometry_msgs::TwistStamped PID_vel(
        geometry_msgs::PoseStamped curr_pose,
        geometry_msgs::PoseStamped targ_pose);

    double current_fcu_thrust_;
};

#endif