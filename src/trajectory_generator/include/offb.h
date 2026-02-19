#ifndef OFFB_H
#define OFFB_H
#include <ros/ros.h>
#include <geometry_msgs/PoseStamped.h> 
#include <mavros_msgs/CommandBool.h> 
#include <mavros_msgs/SetMode.h>   
#include <mavros_msgs/State.h>
#include <geometry_msgs/Pose.h>
#include <nav_msgs/Path.h>
#include "geometry_msgs/TwistStamped.h"
#include <mavros_msgs/CommandHome.h>
#include <mavros_msgs/SetMavFrame.h>
struct XYZ//坐标数据
{
    float x;
    float y;
    float z;
};
class control
{
    private:
        ros::NodeHandle nh;//定义一个句柄
        ros::ServiceClient arming_client;     //解锁服务
        ros::ServiceClient set_mode_client;    //模式设置   offboard
        ros::Publisher local_pos_pub;  ///发布无人机位置控制
        ros::Publisher local_vel_pub;  ///发布无人机速度控制
        ros::Subscriber state_sub;//订阅当前状态
        ros::Subscriber pose_sub;//订阅当前位置
        ros::Subscriber path_sub;      // 订阅生成的优化轨迹
        ros::Publisher realpath_pub;   // 发布实际生成的轨迹
        geometry_msgs::TwistStamped vel;
        XYZ curr_error;//定义当前坐标误差
        XYZ last_error;//定义？？误差
        float kp , ki , kd;//定义控制器增益
    public:
        control()                               //构造函数；
        {
            // control::px4_init();
            control::px4_control();
            // std::cout <<"plan_tra:" << control::plan_tra << std::endl;
        }     
        mavros_msgs::SetMode offb_set_mode;//offboard控制
        mavros_msgs::CommandBool arm_cmd;
        int mode_set (void);//状态设置
        void px4_init(void);
        void planpath_sub(void);   //订阅轨迹
        geometry_msgs::TwistStamped PID_vel(geometry_msgs::PoseStamped cuur_pose , geometry_msgs::PoseStamped targ_pose);  //计算PID
        void px4_follow(void);//计算速度
        void px4_control(void);//计算电机控制指令
        //两个回调函数
        //void trajectory_cb(const nav_msgs::Path::ConstPtr &wp);  //订阅轨迹回调
        //void state_cb(const mavros_msgs::State::ConstPtr& msg);  //订阅无人机状态
};

#endif