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
        "/mavros/local_position/pose", 1, pose_cb);

    vel_sub = nh.subscribe<geometry_msgs::TwistStamped>(
        "/mavros/local_position/velocity_local", 1, vel_cb);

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
    pos_err_pub = nh.advertise<geometry_msgs::PointStamped>("/debug/pos_error", 10);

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

    ros::Time trajectory_start = ros::Time::now(); // 第一个状态的时间
    Eigen::Vector3d current_pos, current_vel;

    // 创建参考轨迹对象
    ReferenceTrajectory ref_traj(20, 0.04);

    // Eigen::Vector3d current_pos;
    // Eigen::Vector3d current_vel;

    while (ros::ok())
    {
        double time_elapsed = (ros::Time::now() - trajectory_start).toSec();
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
        current_pos = Eigen::Vector3d(
            px4_pose.pose.position.x,
            px4_pose.pose.position.y,
            px4_pose.pose.position.z);

        current_vel = Eigen::Vector3d(
            px4_vel.twist.linear.x,
            px4_vel.twist.linear.y,
            px4_vel.twist.linear.z);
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

        // ========== 🔥 准备未来20个轨迹点 ==========
        for (int i = 0; i < 20; i++)
        {
            // 计算未来时刻
            double t_future = time_elapsed + i * 0.04;

            // 查询轨迹
            double accumulated_time = 0.0;
            int segment = -1;
            double local_time = 0.0;

            for (int j = 0; j < planner_ptr_->time.size(); j++)
            {
                if (t_future <= accumulated_time + planner_ptr_->time(j))
                {
                    segment = j;
                    local_time = t_future - accumulated_time;
                    break;
                }
                accumulated_time += planner_ptr_->time(j);
            }

            if (segment == -1)
            {
                segment = planner_ptr_->time.size() - 1;
                local_time = planner_ptr_->time(segment);
            }

            // 查询该时刻的状态
            Eigen::Vector3d future_pos = planner_ptr_->getPosPoly(
                planner_ptr_->poly_coeff, segment, local_time);

            Eigen::Vector3d future_vel = planner_ptr_->getVelPoly(
                planner_ptr_->poly_coeff, segment, local_time);

            Eigen::Vector3d future_acc = planner_ptr_->getAccPoly(
                planner_ptr_->poly_coeff, segment, local_time);

            // 限幅
            double max_acc = 5.0;
            future_acc(0) = std::max(-max_acc, std::min(max_acc, future_acc(0)));
            future_acc(1) = std::max(-max_acc, std::min(max_acc, future_acc(1)));
            future_acc(2) = std::max(-max_acc, std::min(max_acc, future_acc(2)));

            // 设置到参考轨迹
            ref_traj.setPoint(i, future_pos, future_vel, future_acc);
        }
        const TrajectoryPoint &ref_now = ref_traj.getPoint(0);

        geometry_msgs::PoseStamped target_pose_msg;
        target_pose_msg.header.stamp = ros::Time::now();
        target_pose_msg.header.frame_id = "map";
        target_pose_msg.pose.position.x = ref_now.position.x();
        target_pose_msg.pose.position.y = ref_now.position.y();
        target_pose_msg.pose.position.z = ref_now.position.z();
        target_pose_msg.pose.orientation.w = 1.0; // 目标姿态通常默认给1.0

        target_pub.publish(target_pose_msg);

        // ========== 1. 发布当前实际速度 (Real Velocity) ==========
        geometry_msgs::TwistStamped real_vel_msg;
        real_vel_msg.header.stamp = ros::Time::now();
        real_vel_msg.header.frame_id = "map";
        // 直接从 px4_vel 消息中获取
        real_vel_msg.twist.linear.x = px4_vel.twist.linear.x;
        real_vel_msg.twist.linear.y = px4_vel.twist.linear.y;
        real_vel_msg.twist.linear.z = px4_vel.twist.linear.z;
        real_vel_pub.publish(real_vel_msg);

        // ========== 2. 发布当前目标速度 (Target Velocity) ==========
        // 从参考轨迹 ref_traj 的第 0 个点（当前时刻）获取解析速度

        geometry_msgs::TwistStamped target_vel_msg;
        target_vel_msg.header.stamp = ros::Time::now();
        target_vel_msg.header.frame_id = "map";
        target_vel_msg.twist.linear.x = ref_now.velocity.x();
        target_vel_msg.twist.linear.y = ref_now.velocity.y();
        target_vel_msg.twist.linear.z = ref_now.velocity.z();
        target_vel_pub.publish(target_vel_msg);

        geometry_msgs::PointStamped err_msg;
        err_msg.header.stamp = ros::Time::now();
        err_msg.header.frame_id = "map";

        // 计算误差：目标值 - 实际值
        err_msg.point.x = ref_now.position.x() - px4_pose.pose.position.x;
        err_msg.point.y = ref_now.position.y() - px4_pose.pose.position.y;
        err_msg.point.z = ref_now.position.z() - px4_pose.pose.position.z;

        pos_err_pub.publish(err_msg);
        // ==========  将参考轨迹传给MPC ==========
        mpc_->setReferenceTrajectory(ref_traj);

        // ========== NMPC计算（接口简化了） ==========
        double thrust;
        Eigen::Vector3d angular_vel;

        try
        {
            mpc_->computeControl(
                current_pos,
                current_vel,
                current_euler,
                thrust,
                angular_vel);
        }
        catch (const std::exception &e)
        {
            ROS_ERROR("NMPC failed: %s", e.what());
            thrust = mpc_->mass_ * mpc_->g_;
            angular_vel = Eigen::Vector3d::Zero();
        }

        // ========== 发布控制命令 ==========
        mavros_msgs::AttitudeTarget att_cmd;
        att_cmd.header.stamp = ros::Time::now();
        att_cmd.header.frame_id = "map";
        att_cmd.type_mask = mavros_msgs::AttitudeTarget::IGNORE_ATTITUDE;

        double hover_thrust = mpc_->mass_ * mpc_->g_;
        double thrust_normalized = thrust / hover_thrust * 0.707;
        thrust_normalized = std::max(0.0, std::min(1.0, thrust_normalized));
        att_cmd.thrust = thrust_normalized;

        double omega_limit = 2.0;
        att_cmd.body_rate.x = std::max(-omega_limit, std::min(omega_limit, angular_vel(0)));
        att_cmd.body_rate.y = std::max(-omega_limit, std::min(omega_limit, angular_vel(1)));
        att_cmd.body_rate.z = std::max(-omega_limit, std::min(omega_limit, angular_vel(2)));

        att_cmd.orientation = px4_pose.pose.orientation;
        attitude_pub.publish(att_cmd);

        // ========== 日志输出 ==========
        if (loop_count % 10 == 0)
        {
            const TrajectoryPoint &ref_now = ref_traj.getPoint(0);
            Eigen::Vector3d pos_error = ref_now.position - current_pos;

            ROS_INFO("========================================");
            ROS_INFO("Time: %.2f/%.2f s", time_elapsed, total_time);
            ROS_INFO("PosErr: %.3f m", pos_error.norm());
            ROS_INFO("Thrust: %.2f N (%.0f%%)", thrust, thrust_normalized * 100);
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