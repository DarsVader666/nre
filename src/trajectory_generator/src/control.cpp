#include "control.h"
#include "planner.h"
#include <cmath>
#include <tf2/LinearMath/Quaternion.h>
#include <tf2/LinearMath/Matrix3x3.h>

// ============================================================
// 全局变量
// ============================================================
mavros_msgs::State current_state;
geometry_msgs::PoseStamped px4_pose;
sensor_msgs::Imu px4_imu;
geometry_msgs::TwistStamped px4_vel;
nav_msgs::Path plan_tra;
bool trajectory_ready = false;

// ============================================================
// 回调函数
// ============================================================

void state_cb(const mavros_msgs::State::ConstPtr &msg)
{
    current_state = *msg;
    static std::string last_mode = "";
    static bool last_armed = false;

    if (current_state.mode != last_mode || current_state.armed != last_armed)
    {
        ROS_INFO("FCU | Mode: %s | Armed: %s | Connected: %s",
                 current_state.mode.c_str(),
                 current_state.armed ? "YES" : "NO",
                 current_state.connected ? "YES" : "NO");
        last_mode = current_state.mode;
        last_armed = current_state.armed;
    }
}

void pose_cb(const geometry_msgs::PoseStamped::ConstPtr &pt)
{
    px4_pose = *pt;
}

void imu_cb(const sensor_msgs::Imu::ConstPtr &imu)
{
    px4_imu = *imu;
}

void vel_cb(const geometry_msgs::TwistStamped::ConstPtr &vel)
{
    px4_vel = *vel;
}

void trajectory_cb(const nav_msgs::Path::ConstPtr &traj)
{
    plan_tra = *traj;
    if (!trajectory_ready && plan_tra.poses.size() > 0)
    {
        ROS_INFO("Trajectory received! Points: %lu", plan_tra.poses.size());
        trajectory_ready = true;
    }
}

// ============================================================
// Control类实现
// ============================================================

control::control() : mpc_(nullptr), planner_ptr_(nullptr), kp(1.5)
{
    curr_error.x = 0;
    curr_error.y = 0;
    curr_error.z = 0;

    try
    {
        mpc_ = new MPCController();
        ROS_INFO("NMPC controller created successfully");
    }
    catch (const std::exception &e)
    {
        ROS_ERROR("Failed to create NMPC controller: %s", e.what());
        mpc_ = nullptr;
    }
}

control::~control()
{
    if (mpc_ != nullptr)
    {
        delete mpc_;
        mpc_ = nullptr;
    }
}

bool control::mode_set(void)
{
    bool mode_ok = false;
    bool arm_ok = false;

    if (current_state.mode != "OFFBOARD")
    {
        if (set_mode_client.call(offb_set_mode) &&
            offb_set_mode.response.mode_sent)
        {
            ROS_INFO("OFFBOARD mode command sent");
            mode_ok = true;
        }
    }
    else
    {
        mode_ok = true;
    }

    if (!current_state.armed)
    {
        if (arming_client.call(arm_cmd) &&
            arm_cmd.response.success)
        {
            ROS_INFO("ARM command sent");
            arm_ok = true;
        }
    }
    else
    {
        arm_ok = true;
    }

    return (current_state.armed && current_state.mode == "OFFBOARD");
}

void control::px4_init(void)
{
    ROS_INFO("========================================");
    ROS_INFO("  Initializing PX4 MAVROS Connection   ");
    ROS_INFO("========================================");

    state_sub = nh.subscribe<mavros_msgs::State>(
        "/mavros/state", 10, state_cb);

    pose_sub = nh.subscribe<geometry_msgs::PoseStamped>(
        "/mavros/local_position/pose", 10, pose_cb);

    imu_sub = nh.subscribe<sensor_msgs::Imu>(
        "/mavros/imu/data", 10, imu_cb);

    vel_sub = nh.subscribe<geometry_msgs::TwistStamped>(
        "/mavros/local_position/velocity_local", 10, vel_cb);

    local_pos_pub = nh.advertise<geometry_msgs::PoseStamped>(
        "/mavros/setpoint_position/local", 10);

    local_vel_pub = nh.advertise<geometry_msgs::TwistStamped>(
        "/mavros/setpoint_velocity/cmd_vel", 10);

    attitude_pub = nh.advertise<mavros_msgs::AttitudeTarget>(
        "/mavros/setpoint_raw/attitude", 10);

    realpath_pub = nh.advertise<geometry_msgs::PoseStamped>(
        "/real_trajectory", 10);

    arming_client = nh.serviceClient<mavros_msgs::CommandBool>(
        "/mavros/cmd/arming");

    set_mode_client = nh.serviceClient<mavros_msgs::SetMode>(
        "/mavros/set_mode");
    actuator_control_sub_ = nh.subscribe<mavros_msgs::ActuatorControl>(
        "/mavros/target_actuator_control", 10, &control::actuatorControlCallback, this);
    fcu_debug_pub = nh.advertise<geometry_msgs::PointStamped>("/debug/fcu_status", 10);
    target_pub = nh.advertise<geometry_msgs::PoseStamped>("/target_trajectory", 10);
    real_vel_pub = nh.advertise<geometry_msgs::TwistStamped>("/real_vel", 10);
    target_vel_pub = nh.advertise<geometry_msgs::TwistStamped>("/target_vel", 10);

    ros::Rate rate(100.0);
    ROS_INFO("Waiting for FCU connection...");

    int wait_count = 0;
    while (ros::ok() && !current_state.connected)
    {
        ros::spinOnce();
        rate.sleep();

        if (++wait_count % 100 == 0)
        {
            ROS_WARN("Still waiting for FCU... (%d seconds)", wait_count / 20);
        }
    }

    if (!current_state.connected)
    {
        ROS_ERROR("Failed to connect to FCU!");
        return;
    }

    ROS_INFO("✓ FCU Connected!");

    offb_set_mode.request.custom_mode = "OFFBOARD";
    arm_cmd.request.value = true;

    geometry_msgs::PoseStamped init_pose;
    init_pose.header.frame_id = "map";
    init_pose.pose.position.x = 0;
    init_pose.pose.position.y = 0;
    init_pose.pose.position.z = 5.0;
    init_pose.pose.orientation.w = 1.0;

    ROS_INFO("Sending initial setpoints (2 seconds)...");
    ros::Time start_time = ros::Time::now();

    while (ros::ok() && (ros::Time::now() - start_time < ros::Duration(2.0)))
    {
        init_pose.header.stamp = ros::Time::now();
        local_pos_pub.publish(init_pose);
        ros::spinOnce();
        rate.sleep();
    }

    ROS_INFO("✓ Ready for OFFBOARD mode");
}

void control::planpath_sub(void)
{
    path_sub = nh.subscribe<nav_msgs::Path>(
        "/tra_generation", 10, trajectory_cb);
    ROS_INFO("Subscribed to /tra_generation");
}
void control::actuatorControlCallback(const mavros_msgs::ActuatorControl::ConstPtr &msg)
{
    current_fcu_thrust_ = msg->controls[3]; // 多旋翼推力在 controls[3]
}
// ============================================================
// 改进版NMPC轨迹跟踪（使用解析速度）
// ============================================================
void control::px4_follow_nmpc(void)
{
    ros::Time mission_start = ros::Time::now();
    ros::Duration(0.5).sleep(); // 等待消息稳定

    ros::Time now = ros::Time::now();
    ros::Time pose_stamp = px4_pose.header.stamp;
    ros::Time vel_stamp = px4_vel.header.stamp;

    double delay_pose = (now - pose_stamp).toSec();
    double delay_vel = (now - vel_stamp).toSec();

    ROS_ERROR("时间戳延迟检测:");
    ROS_ERROR("  ros::Time::now()  = %.6f", now.toSec());
    ROS_ERROR("  px4_pose.stamp    = %.6f", pose_stamp.toSec());
    ROS_ERROR("  延迟 = %.3f s = %.0f ms", delay_pose, delay_pose * 1000);

    if (plan_tra.poses.size() == 0)
    {
        ROS_ERROR("Trajectory is empty!");
        return;
    }

    if (mpc_ == nullptr)
    {
        ROS_ERROR("NMPC controller not initialized!");
        return;
    }

    if (planner_ptr_ == nullptr || planner_ptr_->poly_coeff.rows() == 0)
    {
        ROS_ERROR("Planner not set or coefficients empty!");
        ROS_ERROR("Cannot compute analytical velocity!");
        return;
    }

    ROS_INFO("========================================");
    ROS_INFO("  Starting NMPC Trajectory Following    ");
    ROS_INFO("  Total points: %lu", plan_tra.poses.size());
    ROS_INFO("  Control frequency: 10 Hz");
    ROS_INFO("  Using analytical velocity from planner");
    ROS_INFO("========================================");

    geometry_msgs::PoseStamped real_path;
    real_path.header.frame_id = "map";

    ros::Rate rate(100); // 100Hz

    // ========== 计算轨迹总时间 ==========
    double total_time = planner_ptr_->time.sum();
    ROS_INFO("Total trajectory time: %.2f seconds", total_time);

    
    int loop_count = 0;

    ros::Time trajectory_start = px4_pose.header.stamp;  // 第一个状态的时间


    while (ros::ok())
    {
        double time_elapsed = (px4_pose.header.stamp - trajectory_start).toSec()+0.5;

        // 检查是否完成
        if (time_elapsed >= total_time)
        {
            ROS_INFO("✓ Trajectory time completed!");
            break;
        }

        // ========== 记录实际轨迹 ==========
        geometry_msgs::PoseStamped pose;
        pose.header.frame_id = "map";
        pose.header.stamp = ros::Time::now();
        pose.pose = px4_pose.pose;
        real_path.header.stamp = ros::Time::now();
        realpath_pub.publish(pose);

        // ========== 获取当前状态 ==========
        Eigen::Vector3d current_pos(
            px4_pose.pose.position.x,
            px4_pose.pose.position.y,
            px4_pose.pose.position.z);

        Eigen::Vector3d current_vel(
            px4_vel.twist.linear.x,
            px4_vel.twist.linear.y,
            px4_vel.twist.linear.z);

        // 发布当前速度
        geometry_msgs::TwistStamped real_vel_msg;
        real_vel_msg.header.stamp = ros::Time::now();
        real_vel_msg.header.frame_id = "map";
        real_vel_msg.twist.linear.x = current_vel(0);
        real_vel_msg.twist.linear.y = current_vel(1);
        real_vel_msg.twist.linear.z = current_vel(2);
        // 如果有角速度目标，也填充 angular 字段
        real_vel_pub.publish(real_vel_msg);

        // 欧拉角转换
        tf2::Quaternion q_tf(
            px4_pose.pose.orientation.x,
            px4_pose.pose.orientation.y,
            px4_pose.pose.orientation.z,
            px4_pose.pose.orientation.w);

        tf2::Matrix3x3 m(q_tf);
        double roll, pitch, yaw;
        m.getRPY(roll, pitch, yaw);
        Eigen::Vector3d current_euler(roll, pitch, yaw);

        // ========== 从planner获取目标状态（关键改进！）==========
        // 找到当前时间对应的轨迹段
        double accumulated_time = 0.0;
        int segment = -1;
        double local_time = 0.0;

        for (int i = 0; i < planner_ptr_->time.size(); i++)
        {
            if (time_elapsed <= accumulated_time + planner_ptr_->time(i))
            {
                segment = i;
                local_time = time_elapsed - accumulated_time;
                break;
            }
            accumulated_time += planner_ptr_->time(i);
        }

        // 如果超出时间，使用最后一段
        if (segment == -1)
        {
            segment = planner_ptr_->time.size() - 1;
            local_time = planner_ptr_->time(segment);
        }

        // 从多项式直接计算位置和速度（解析解，无噪声！）
        Eigen::Vector3d target_pos = planner_ptr_->getPosPoly(
            planner_ptr_->poly_coeff, segment, local_time);

        Eigen::Vector3d target_poss = planner_ptr_->getPosPoly(
            planner_ptr_->poly_coeff, segment, local_time-0.5);
        
        // ========== 发布目标轨迹点 ==========
        geometry_msgs::PoseStamped target_msg;
        target_msg.header.frame_id = "map";
        target_msg.header.stamp = ros::Time::now(); // 使用当前时间戳
        target_msg.pose.position.x = target_poss(0);
        target_msg.pose.position.y = target_poss(1);
        target_msg.pose.position.z = target_poss(2);
        target_msg.pose.orientation.w = 1.0; // 默认姿态
        target_pub.publish(target_msg);

        Eigen::Vector3d target_vel = planner_ptr_->getVelPoly(
            planner_ptr_->poly_coeff, segment, local_time);
        // ========== 发布目标速度 ==========
        geometry_msgs::TwistStamped target_vel_msg;
        target_vel_msg.header.stamp = ros::Time::now();
        target_vel_msg.header.frame_id = "map";
        target_vel_msg.twist.linear.x = target_vel(0);
        target_vel_msg.twist.linear.y = target_vel(1);
        target_vel_msg.twist.linear.z = target_vel(2);
        // 如果有角速度目标，也填充 angular 字段
        target_vel_pub.publish(target_vel_msg);

        double thrust;
        Eigen::Vector3d angular_vel;
        double max_v = 10.0; // 设置最大参考速度为 5.0 m/s
        target_vel(0) = std::max(-max_v, std::min(max_v, target_vel(0)));
        target_vel(1) = std::max(-max_v, std::min(max_v, target_vel(1)));
        target_vel(2) = std::max(-max_v, std::min(max_v, target_vel(2)));

        try
        {
            mpc_->computeControl(
                current_pos, current_vel, current_euler,
                target_pos, target_vel, // 使用解析速度！
                thrust, angular_vel);
        }
        catch (const std::exception &e)
        {
            ROS_ERROR("NMPC computation failed: %s", e.what());
            thrust = mpc_->mass_ * mpc_->g_;
            angular_vel = Eigen::Vector3d::Zero();
        }

        // ========== 发布控制命令 ==========
        mavros_msgs::AttitudeTarget att_cmd;
        att_cmd.header.stamp = ros::Time::now();
        att_cmd.header.frame_id = "map";
        att_cmd.type_mask = mavros_msgs::AttitudeTarget::IGNORE_ATTITUDE;

        // 推力归一化
        // double max_thrust = mpc_->mass_ * mpc_->g_;
        double hover_thrust = mpc_->mass_ * mpc_->g_;
        double max_thrust = hover_thrust / 0.5;
        double thrust_normalized = thrust / hover_thrust * 0.707;
        thrust_normalized = std::max(0.0, std::min(1.0, thrust_normalized));
        // thrust_normalized = 0.707;
        att_cmd.thrust = thrust_normalized;

        geometry_msgs::PointStamped debug_msg;
        debug_msg.header.stamp = ros::Time::now();
        debug_msg.point.x = thrust_normalized;                       // NMPC 发出的
        debug_msg.point.y = current_fcu_thrust_;                     // FCU 回传的
        debug_msg.point.z = thrust_normalized - current_fcu_thrust_; // 延迟/差值

        fcu_debug_pub.publish(debug_msg);

        // 角速度限幅
        double omega_limit = 2.0;
        att_cmd.body_rate.x = std::max(-omega_limit, std::min(omega_limit, angular_vel(0)));
        att_cmd.body_rate.y = std::max(-omega_limit, std::min(omega_limit, angular_vel(1)));
        att_cmd.body_rate.z = std::max(-omega_limit, std::min(omega_limit, angular_vel(2)));

        att_cmd.orientation.x = px4_pose.pose.orientation.x;
        att_cmd.orientation.y = px4_pose.pose.orientation.y;
        att_cmd.orientation.z = px4_pose.pose.orientation.z;
        att_cmd.orientation.w = px4_pose.pose.orientation.w;

        attitude_pub.publish(att_cmd);

        
        // ========== 详细日志 ==========
        if (loop_count % 10 == 0)
        {
            Eigen::Vector3d pos_error = target_poss - current_pos;
            Eigen::Vector3d vel_error = target_vel - current_vel;

            ROS_INFO("========================================");
            ROS_INFO("Time: %.2f/%.2f s (%.0f%%) | Seg: %d | LocalT: %.2f",
                     time_elapsed, total_time,
                     100.0 * time_elapsed / total_time,
                     segment, local_time);
            ROS_INFO("PosErr: [%.3f,%.3f,%.3f] = %.3f m",
                     pos_error(0), pos_error(1), pos_error(2),
                     pos_error.norm());
            ROS_INFO("VelErr: %.3f m/s", vel_error.norm());
            ROS_INFO("Thrust: %.2f N (%.0f%%) | ω:[%.2f,%.2f,%.2f]",
                     thrust, thrust_normalized * 100,
                     angular_vel(0), angular_vel(1), angular_vel(2));
            ROS_INFO("Current: P[%.2f,%.2f,%.2f] V[%.2f,%.2f,%.2f]",
                     current_pos(0), current_pos(1), current_pos(2),
                     current_vel(0), current_vel(1), current_vel(2));
            ROS_INFO("Target:  P[%.2f,%.2f,%.2f] V[%.2f,%.2f,%.2f]",
                     target_poss(0), target_poss(1), target_poss(2),
                     target_vel(0), target_vel(1), target_vel(2));
            ROS_INFO("Sent thrust: %.3f, FCU thrust: %.3f", thrust_normalized, current_fcu_thrust_);
            ROS_INFO("========================================");

        }

        loop_count++;
        ros::spinOnce();
        rate.sleep();
    }

    ROS_INFO("✓ NMPC trajectory following completed!");

    // 悬停2秒
    ROS_INFO("Hovering for 2 seconds...");
    for (int i = 0; i < 100; i++)
    {
        mavros_msgs::AttitudeTarget hover_cmd;
        hover_cmd.header.stamp = ros::Time::now();
        hover_cmd.type_mask = mavros_msgs::AttitudeTarget::IGNORE_ATTITUDE;
        hover_cmd.thrust = 0.707;
        hover_cmd.body_rate.x = 0;
        hover_cmd.body_rate.y = 0;
        hover_cmd.body_rate.z = 0;
        attitude_pub.publish(hover_cmd);

        ros::spinOnce();
        rate.sleep();
    }
}

void control::px4_control(void)
{
    px4_init();

    if (!trajectory_ready || plan_tra.poses.size() == 0)
    {
        ROS_ERROR("Trajectory not ready! Cannot start control.");
        return;
    }

    ROS_INFO("Trajectory ready with %lu points", plan_tra.poses.size());

    geometry_msgs::PoseStamped first_point;
    if (plan_tra.poses.size() > 0)
    {
        first_point = plan_tra.poses[0];
    }
    else
    {
        first_point.header.frame_id = "map";
        first_point.pose.position.x = 0;
        first_point.pose.position.y = 0;
        first_point.pose.position.z = 2.0;
        first_point.pose.orientation.w = 1.0;
    }

    ros::Rate rate(100);
    ros::Time last_request = ros::Time::now();
    bool mission_started = false;

    ROS_INFO("========================================");
    ROS_INFO("  Attempting to enable OFFBOARD mode   ");
    ROS_INFO("========================================");

    while (ros::ok() && !mission_started)
    {
        first_point.header.stamp = ros::Time::now();
        local_pos_pub.publish(first_point);

        if (ros::Time::now() - last_request > ros::Duration(5.0))
        {
            if (current_state.mode != "OFFBOARD")
            {
                if (set_mode_client.call(offb_set_mode) &&
                    offb_set_mode.response.mode_sent)
                {
                    ROS_INFO("OFFBOARD mode command sent");
                }
            }
            else if (!current_state.armed)
            {
                if (arming_client.call(arm_cmd) &&
                    arm_cmd.response.success)
                {
                    ROS_INFO("ARM command sent");
                }
            }

            last_request = ros::Time::now();
        }

        if (current_state.mode == "OFFBOARD" && current_state.armed)
        {
            ROS_INFO("========================================");
            ROS_INFO("  ✓ OFFBOARD mode activated!           ");
            ROS_INFO("  ✓ Vehicle armed!                     ");
            ROS_INFO("  Starting mission in 2 seconds...     ");
            ROS_INFO("========================================");

             ros::Duration(2.0).sleep();
            mission_started = true;
            break;
        }

        ros::spinOnce();
        rate.sleep();
    }

    if (mission_started)
    {
        ROS_INFO("Using NMPC controller");
        px4_follow_nmpc();

        ROS_INFO("========================================");
        ROS_INFO("  Mission completed successfully!       ");
        ROS_INFO("========================================");
    }
    else
    {
        ROS_ERROR("Failed to start mission - OFFBOARD not activated");
    }
}

geometry_msgs::TwistStamped control::PID_vel(
    geometry_msgs::PoseStamped curr_pose,
    geometry_msgs::PoseStamped targ_pose)
{
    geometry_msgs::TwistStamped _vel;
    _vel.header.frame_id = "map";
    _vel.header.stamp = ros::Time::now();

    curr_error.x = targ_pose.pose.position.x - curr_pose.pose.position.x;
    curr_error.y = targ_pose.pose.position.y - curr_pose.pose.position.y;
    curr_error.z = targ_pose.pose.position.z - curr_pose.pose.position.z;

    _vel.twist.linear.x = curr_error.x * kp;
    _vel.twist.linear.y = curr_error.y * kp;
    _vel.twist.linear.z = curr_error.z * kp;

    double max_vel = 2.0;
    _vel.twist.linear.x = std::max(-max_vel, std::min(max_vel, _vel.twist.linear.x));
    _vel.twist.linear.y = std::max(-max_vel, std::min(max_vel, _vel.twist.linear.y));
    _vel.twist.linear.z = std::max(-max_vel, std::min(max_vel, _vel.twist.linear.z));

    return _vel;
}

void control::px4_follow_pid(void)
{
    // PID implementation (not shown for brevity)
}

// ============================================================
// Main函数（关键：设置planner指针）
// ============================================================
int main(int argc, char **argv)
{
    ros::init(argc, argv, "offb_node");

    ROS_INFO("========================================");
    ROS_INFO("  OFFBOARD Control Node Started         ");
    ROS_INFO("  Using NMPC for trajectory tracking    ");
    ROS_INFO("========================================");

    // ========== 步骤1: 生成轨迹 ==========
    ROS_INFO("\nStep 1: Generating trajectory...");
    planner planner_obj;
    planner_obj.getparam();

    if (!planner_obj.getparam_success())
    {
        ROS_ERROR("Failed to load waypoint parameters!");
        return -1;
    }

    planner_obj.poly_coeff = planner_obj.getcoeff();
    plan_tra = planner_obj.trajectory_path();

    if (plan_tra.poses.size() > 0)
    {
        ROS_INFO("✓ Trajectory generated: %lu points", plan_tra.poses.size());
        trajectory_ready = true;
    }
    else
    {
        ROS_ERROR("✗ Failed to generate trajectory!");
        return -1;
    }

    // ========== 步骤2: 启动控制 ==========
    ROS_INFO("\nStep 2: Initializing controller...");
    control control_obj;

    // ========== 关键：设置planner指针！==========
    control_obj.setPlanner(&planner_obj);
    ROS_INFO("✓ Planner linked to controller");

    ROS_INFO("\nStep 3: Starting flight control...");
    control_obj.px4_control();

    ROS_INFO("\nNode shutting down gracefully.");
    return 0;
}