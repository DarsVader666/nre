#include "control.h"
#include "planner.h"

// 全局变量
mavros_msgs::State current_state;
nav_msgs::Path plan_tra;
geometry_msgs::PoseStamped px4_pose;
bool trajectory_ready = false;

// 回调函数
void state_cb(const mavros_msgs::State::ConstPtr& msg)
{
    current_state = *msg;
    // 只在状态变化时打印
    static std::string last_mode = "";
    if(current_state.mode != last_mode) {
        ROS_INFO("Flight Mode: %s, Armed: %d", 
                 current_state.mode.c_str(), current_state.armed);
        last_mode = current_state.mode;
    }
}
 
void trajectory_cb(const nav_msgs::Path::ConstPtr &wp)
{
    plan_tra = *wp;
    if(!trajectory_ready && plan_tra.poses.size() > 0) {
        ROS_INFO("Trajectory received! Total points: %lu", plan_tra.poses.size());
        trajectory_ready = true;
    }
}

void pose_cb(const geometry_msgs::PoseStamped::ConstPtr &pt)
{
    px4_pose = *pt;
}

/*
 * 模式设置和解锁
 */
bool control::mode_set(void)
{
    bool mode_ok = false;
    bool arm_ok = false;
    
    // 设置OFFBOARD模式
    if(current_state.mode != "OFFBOARD") {
        if(set_mode_client.call(offb_set_mode) && offb_set_mode.response.mode_sent) {
            ROS_INFO("Offboard mode command sent");
            mode_ok = true;
        }
    } else {
        mode_ok = true;
    }

    // 解锁
    if(!current_state.armed) {
        if(arming_client.call(arm_cmd) && arm_cmd.response.success) {
            ROS_INFO("Vehicle armed");
            arm_ok = true;
        }
    } else {
        arm_ok = true;
    }

    return (current_state.armed && current_state.mode == "OFFBOARD");
}

/*
 * 初始化PX4
 */
void control::px4_init(void)
{
    ROS_INFO("=== Initializing PX4 Connection ===");
    
    // 订阅和发布
    state_sub = nh.subscribe<mavros_msgs::State>("/mavros/state", 10, state_cb);
    pose_sub = nh.subscribe<geometry_msgs::PoseStamped>("/mavros/local_position/pose", 10, pose_cb);
    
    local_pos_pub = nh.advertise<geometry_msgs::PoseStamped>("/mavros/setpoint_position/local", 10);
    local_vel_pub = nh.advertise<geometry_msgs::TwistStamped>("/mavros/setpoint_velocity/cmd_vel", 10);
    realpath_pub = nh.advertise<nav_msgs::Path>("/real_trajectory", 10);
    
    arming_client = nh.serviceClient<mavros_msgs::CommandBool>("/mavros/cmd/arming");
    set_mode_client = nh.serviceClient<mavros_msgs::SetMode>("/mavros/set_mode");
    
    // 等待MAVROS连接
    ros::Rate rate(20.0);
    ROS_INFO("Waiting for FCU connection...");
    while(ros::ok() && !current_state.connected) {
        ros::spinOnce();
        rate.sleep();
    }
    ROS_INFO("FCU Connected!");
    
    // 准备OFFBOARD模式和解锁命令
    offb_set_mode.request.custom_mode = "OFFBOARD";
    arm_cmd.request.value = true;
    
    // *** 关键！在切换OFFBOARD前必须持续发送setpoint至少2秒 ***
    geometry_msgs::PoseStamped init_pose;
    init_pose.header.frame_id = "map";
    init_pose.pose.position.x = 0;
    init_pose.pose.position.y = 0;
    init_pose.pose.position.z = 2.0;  // 起飞到2米高度
    init_pose.pose.orientation.w = 1.0;
    
    ROS_INFO("Sending setpoints before OFFBOARD (2 seconds)...");
    ros::Time last_request = ros::Time::now();
    
    // 发送setpoint 2秒以上
    while(ros::ok() && (ros::Time::now() - last_request < ros::Duration(2.0))) {
        init_pose.header.stamp = ros::Time::now();
        local_pos_pub.publish(init_pose);
        ros::spinOnce();
        rate.sleep();
    }
    
    ROS_INFO("Ready to switch to OFFBOARD mode");
}

/*
 * 订阅轨迹（如果需要从另一个节点接收）
 */
void control::planpath_sub(void)
{
    path_sub = nh.subscribe<nav_msgs::Path>("/tra_generation", 10, trajectory_cb);
    ROS_INFO("Subscribed to /tra_generation");
}

/*
 * PID速度控制
 */
geometry_msgs::TwistStamped control::PID_vel(
    geometry_msgs::PoseStamped curr_pose, 
    geometry_msgs::PoseStamped targ_pose)
{
    geometry_msgs::TwistStamped _vel;
    _vel.header.frame_id = "map";
    _vel.header.stamp = ros::Time::now();

    // 误差 = 目标 - 当前（正确的方向）
    curr_error.x = targ_pose.pose.position.x - curr_pose.pose.position.x;
    curr_error.y = targ_pose.pose.position.y - curr_pose.pose.position.y;
    curr_error.z = targ_pose.pose.position.z - curr_pose.pose.position.z;

    // PID控制（使用正的kp）
    _vel.twist.linear.x = curr_error.x * kp;
    _vel.twist.linear.y = curr_error.y * kp;
    _vel.twist.linear.z = curr_error.z * kp;
    
    // 速度限幅（防止速度过大）
    double max_vel = 2.0;  // m/s
    _vel.twist.linear.x = std::max(-max_vel, std::min(max_vel, _vel.twist.linear.x));
    _vel.twist.linear.y = std::max(-max_vel, std::min(max_vel, _vel.twist.linear.y));
    _vel.twist.linear.z = std::max(-max_vel, std::min(max_vel, _vel.twist.linear.z));

    return _vel;
}

/*
 * 路径跟随
 */
void control::px4_follow(void)
{
    if(plan_tra.poses.size() == 0) {
        ROS_ERROR("Trajectory is empty! Cannot follow.");
        return;
    }
    
    ROS_INFO("Starting trajectory following with %lu points...", plan_tra.poses.size());
    
    geometry_msgs::PoseStamped pose;
    nav_msgs::Path real_path;
    real_path.header.frame_id = "map";
    
    ros::Rate rate(60);
    
    for(int i = 0; i < plan_tra.poses.size(); i++)
    {
        if(!ros::ok()) break;
        
        // 记录实际位置
        pose.header.frame_id = "map";
        pose.header.stamp = ros::Time::now();
        pose.pose = px4_pose.pose;
        real_path.poses.push_back(pose);
        real_path.header.stamp = ros::Time::now();
        realpath_pub.publish(real_path);

        // 获取目标点
        geometry_msgs::PoseStamped target = plan_tra.poses[i];
        
        // 计算并发布控制速度
        vel = PID_vel(px4_pose, target);
        local_vel_pub.publish(vel);
        
        // 同时发布位置目标（推荐）
        local_pos_pub.publish(target);
        
        // 打印进度
        if(i % 50 == 0) {
            double error = sqrt(curr_error.x*curr_error.x + 
                              curr_error.y*curr_error.y + 
                              curr_error.z*curr_error.z);
            ROS_INFO("Progress: %d/%lu, Error: %.3fm", 
                     i, plan_tra.poses.size(), error);
        }
        
        ros::spinOnce();
        rate.sleep();
    }
    
    ROS_INFO("Trajectory following completed!");
}

/*
 * 主控制函数
 */
void control::px4_control(void)
{
    kp = 1.5;  // 使用正的增益
    
    px4_init();
    
    // 如果轨迹还没准备好，等待
    if(!trajectory_ready || plan_tra.poses.size() == 0) {
        ROS_ERROR("Trajectory not ready! Check if planner generated trajectory.");
        return;
    }
    
    ROS_INFO("Trajectory ready with %lu points", plan_tra.poses.size());
    
    // 准备第一个目标点（起飞点）
    geometry_msgs::PoseStamped first_point;
    if(plan_tra.poses.size() > 0) {
        first_point = plan_tra.poses[0];
    } else {
        first_point.pose.position.z = 2.0;
        first_point.pose.orientation.w = 1.0;
    }
    first_point.header.frame_id = "map";
    
    ros::Rate rate(20);
    ros::Time last_request = ros::Time::now();
    bool offboard_enabled = false;
    
    ROS_INFO("Attempting to enable OFFBOARD mode...");
    
    while(ros::ok())
    {
        // 持续发送目标点（非常重要！）
        first_point.header.stamp = ros::Time::now();
        local_pos_pub.publish(first_point);
        
        // 每5秒尝试一次切换模式
        if(current_state.mode != "OFFBOARD" && 
           (ros::Time::now() - last_request > ros::Duration(5.0))) {
            
            if(set_mode_client.call(offb_set_mode) && 
               offb_set_mode.response.mode_sent) {
                ROS_INFO("OFFBOARD mode command sent");
            }
            last_request = ros::Time::now();
        } else {
            // 尝试解锁
            if(!current_state.armed && 
               (ros::Time::now() - last_request > ros::Duration(5.0))) {
                
                if(arming_client.call(arm_cmd) && 
                   arm_cmd.response.success) {
                    ROS_INFO("Vehicle arm command sent");
                }
                last_request = ros::Time::now();
            }
        }
        
        // 一旦进入OFFBOARD模式，开始轨迹跟踪
        if(current_state.mode == "OFFBOARD" && !offboard_enabled) {
            ROS_INFO("OFFBOARD mode activated! Starting mission in 2 seconds...");
            ros::Duration(2.0).sleep();  // 等待2秒让系统稳定
            offboard_enabled = true;
            px4_follow();
            ROS_INFO("Mission completed!");
            break;  // 任务完成后退出
        }
        
        ros::spinOnce();
        rate.sleep();
    }
}

/*
 * Main函数
 */
int main(int argc, char **argv)
{
    ros::init(argc, argv, "offb_node");
    ROS_INFO("=== OFFBOARD Control Node Started ===");
    
    // 1. 生成轨迹
    planner planner_obj;
    planner_obj.getparam();
    planner_obj.poly_coeff = planner_obj.getcoeff();
    plan_tra = planner_obj.trajectory_path();
    
    if(plan_tra.poses.size() > 0) {
        ROS_INFO("Trajectory generated: %lu points", plan_tra.poses.size());
        trajectory_ready = true;
    } else {
        ROS_ERROR("Failed to generate trajectory!");
        return -1;
    }
    
    // 2. 启动控制
    control control_obj;
    control_obj.px4_control();
    
    return 0;
}