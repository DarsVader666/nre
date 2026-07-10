#include <algorithm>
#include <cmath>
#include <string>

#include <Eigen/Eigen>
#include <geometry_msgs/msg/pose_stamped.hpp>
#include <geometry_msgs/msg/twist_stamped.hpp>
#include <geometry_msgs/msg/twist_with_covariance_stamped.hpp>
#include <px4_msgs/msg/timesync_status.hpp>
#include <px4_msgs/msg/vehicle_odometry.hpp>
#include <rclcpp/rclcpp.hpp>
#include <tf2/LinearMath/Matrix3x3.h>
#include <tf2/LinearMath/Quaternion.h>

namespace
{
Eigen::Matrix3d quat_to_rot(double x, double y, double z, double w)
{
    Eigen::Quaterniond q(w, x, y, z);
    if (q.norm() < 1e-9)
    {
        return Eigen::Matrix3d::Identity();
    }
    q.normalize();
    return q.toRotationMatrix();
}

tf2::Quaternion rot_to_tf_quat(const Eigen::Matrix3d &R)
{
    Eigen::Quaterniond q(R);
    q.normalize();
    return tf2::Quaternion(q.x(), q.y(), q.z(), q.w());
}
}  // namespace

class XingyingTransformNode : public rclcpp::Node
{
public:
    XingyingTransformNode() : Node("xingying_transform_node")
    {
        pose_topic_ = declare_parameter<std::string>("xingying_pose_topic", "/vrpn_mocap/yeshouxianbei/pose");
        twist_topic_ = declare_parameter<std::string>("xingying_twist_topic", "/vrpn_mocap/yeshouxianbei/twist");
        estimate_velocity_from_pose_ = declare_parameter<bool>("estimate_velocity_from_pose", true);
        publish_visual_odometry_ = declare_parameter<bool>("publish_visual_odometry", true);
        publish_mavros_vision_pose_ = declare_parameter<bool>("publish_mavros_vision_pose", true);
        publish_mavros_mocap_pose_ = declare_parameter<bool>("publish_mavros_mocap_pose", true);
        publish_mavros_vision_speed_ = declare_parameter<bool>("publish_mavros_vision_speed", true);
        visual_odometry_topic_ = declare_parameter<std::string>(
            "visual_odometry_topic", "/fmu/in/vehicle_visual_odometry");
        mavros_vision_pose_topic_ = declare_parameter<std::string>(
            "mavros_vision_pose_topic", "/mavros/vision_pose/pose");
        mavros_mocap_pose_topic_ = declare_parameter<std::string>(
            "mavros_mocap_pose_topic", "/mavros/mocap/pose");
        mavros_vision_speed_topic_ = declare_parameter<std::string>(
            "mavros_vision_speed_topic", "/mavros/vision_speed/speed_twist_cov");
        ev_position_variance_ = declare_parameter<double>("ev_position_variance", 0.0025);
        ev_orientation_variance_ = declare_parameter<double>("ev_orientation_variance", 0.01);
        ev_velocity_variance_ = declare_parameter<double>("ev_velocity_variance", 0.01);
        ev_quality_ = declare_parameter<int>("ev_quality", 100);

        origin_W_ = Eigen::Vector3d(
            declare_parameter<double>("origin_x", -1.471546),
            declare_parameter<double>("origin_y", -1.211355),
            declare_parameter<double>("origin_z", 0.159175));

        R_W_N_ << 0.0, 1.0, 0.0,
                  1.0, 0.0, 0.0,
                  0.0, 0.0, -1.0;

        R_Flu_Frd_ << 1.0, 0.0, 0.0,
                      0.0, -1.0, 0.0,
                      0.0, 0.0, -1.0;
                  
        R_calib_raw_ = quat_to_rot(
            declare_parameter<double>("calib_qx", 0.772687),
            declare_parameter<double>("calib_qy", -0.045688),
            declare_parameter<double>("calib_qz", 0.591262),
            declare_parameter<double>("calib_qw", -0.226444));

        auto qos = rclcpp::QoS(rclcpp::KeepLast(50)).best_effort();
        pose_sub_ = create_subscription<geometry_msgs::msg::PoseStamped>(
            pose_topic_, qos, std::bind(&XingyingTransformNode::pose_cb, this, std::placeholders::_1));
            
        // timesync_sub_ = create_subscription<px4_msgs::msg::TimesyncStatus>(
        //     "/fmu/out/timesync_status", rclcpp::SensorDataQoS(),
        //     std::bind(&XingyingTransformNode::timesync_cb, this, std::placeholders::_1));

        if (!twist_topic_.empty())
        {
            twist_sub_ = create_subscription<geometry_msgs::msg::TwistStamped>(
                twist_topic_, qos, std::bind(&XingyingTransformNode::twist_cb, this, std::placeholders::_1));
        }
        pose_ned_pub_ = create_publisher<geometry_msgs::msg::PoseStamped>("/xingying/pose_ned", 10);
        vel_ned_pub_ = create_publisher<geometry_msgs::msg::TwistStamped>("/xingying/vel_ned", 10);
        pose_enu_pub_ = create_publisher<geometry_msgs::msg::PoseStamped>("/real_trajectory", 10);
        vel_enu_pub_ = create_publisher<geometry_msgs::msg::TwistStamped>("/real_vel", 10);
        if (publish_visual_odometry_)
        {
            visual_odom_pub_ = create_publisher<px4_msgs::msg::VehicleOdometry>(visual_odometry_topic_, 10);
        }
        if (publish_mavros_vision_pose_)
        {
            mavros_vision_pose_pub_ = create_publisher<geometry_msgs::msg::PoseStamped>(mavros_vision_pose_topic_, 10);
        }
        if (publish_mavros_mocap_pose_)
        {
            mavros_mocap_pose_pub_ = create_publisher<geometry_msgs::msg::PoseStamped>(mavros_mocap_pose_topic_, 10);
        }
        if (publish_mavros_vision_speed_)
        {
            mavros_vision_speed_pub_ = create_publisher<geometry_msgs::msg::TwistWithCovarianceStamped>(
                mavros_vision_speed_topic_, 10);
        }

        RCLCPP_INFO(get_logger(), "Xingying transform-only node started");
        RCLCPP_INFO(get_logger(), "Input pose: %s | twist: %s",
                    pose_topic_.c_str(), twist_topic_.empty() ? "(disabled)" : twist_topic_.c_str());
        RCLCPP_INFO(get_logger(), "Output: /xingying/pose_ned, /xingying/vel_ned, /real_trajectory, /real_vel");
        if (publish_mavros_vision_pose_)
        {
            RCLCPP_INFO(get_logger(), "MAVROS vision pose: %s", mavros_vision_pose_topic_.c_str());
        }
        if (publish_mavros_mocap_pose_)
        {
            RCLCPP_INFO(get_logger(), "MAVROS mocap pose: %s", mavros_mocap_pose_topic_.c_str());
        }
        if (publish_mavros_vision_speed_)
        {
            RCLCPP_INFO(get_logger(), "MAVROS vision speed: %s", mavros_vision_speed_topic_.c_str());
        }
        if (publish_visual_odometry_)
        {
            RCLCPP_INFO(get_logger(), "PX4 visual odometry: %s", visual_odometry_topic_.c_str());
        }
        RCLCPP_INFO(get_logger(), "Fixed Xingying origin W: [%.6f, %.6f, %.6f]",
                    origin_W_(0), origin_W_(1), origin_W_(2));
    }

private:
    void pose_cb(const geometry_msgs::msg::PoseStamped::SharedPtr msg)
    {
        const Eigen::Vector3d pos_W(
            msg->pose.position.x,
            msg->pose.position.y,
            msg->pose.position.z);
        Eigen::Vector4d quat_xyzw(
            msg->pose.orientation.x,
            msg->pose.orientation.y,
            msg->pose.orientation.z,
            msg->pose.orientation.w);

        if (!pos_W.allFinite() || !quat_xyzw.allFinite() || quat_xyzw.norm() < 1e-9)
        {
            RCLCPP_WARN_THROTTLE(get_logger(), *get_clock(), 1000, "Ignoring invalid Xingying pose sample");
            return;
        }
        quat_xyzw.normalize();

        const rclcpp::Time receive_time = now();
        rclcpp::Time msg_stamp(msg->header.stamp);
        if (msg_stamp.nanoseconds() == 0)
        {
            msg_stamp = receive_time;
        }

        const Eigen::Vector3d pos_ENU = pos_W - origin_W_;
        const Eigen::Matrix3d R_now_raw = quat_to_rot(quat_xyzw(0), quat_xyzw(1), quat_xyzw(2), quat_xyzw(3));
        const Eigen::Matrix3d R_Flu_Enu = R_now_raw * R_calib_raw_.transpose();
        const tf2::Quaternion quat_ENU = rot_to_tf_quat(R_Flu_Enu);
        const Eigen::Vector3d pos_NED = R_W_N_ * pos_ENU;
        const Eigen::Matrix3d R_Frd_Ned = R_W_N_ * R_Flu_Enu * R_Flu_Frd_;
        // Keep the standalone transform path numerically aligned with the PX4 NED/FRD convention.
        const Eigen::Matrix3d R_F_N = R_Frd_Ned;
        const tf2::Quaternion quat_NED = rot_to_tf_quat(R_F_N);

        if (estimate_velocity_from_pose_ && last_pose_valid_)
        {
            const double dt = (msg_stamp - last_pose_stamp_).seconds();
            if (dt > 1e-4 && dt < 1.0)
            {
                const Eigen::Vector3d vel_ENU = (pos_ENU - last_pos_ENU_) / dt;
                current_vel_NED_ = R_W_N_ * vel_ENU;
            }
        }

        current_pos_NED_ = pos_NED;
        current_quat_NED_ = quat_NED;
        last_pos_ENU_ = pos_ENU;
        last_pos_NED_ = pos_NED;
        last_pose_stamp_ = msg_stamp;
        last_pose_valid_ = true;

        publish_pose_ned(msg->header, msg_stamp, pos_NED, quat_NED);
        publish_pose_enu(msg_stamp, pos_ENU, quat_ENU);
        publish_vel_outputs(msg_stamp);
        publish_visual_odom(msg_stamp, pos_NED, quat_NED);

        RCLCPP_INFO_THROTTLE(get_logger(), *get_clock(), 1000,
                             "Xingying NED p=[%.3f %.3f %.3f], ENU p=[%.3f %.3f %.3f]",
                             pos_NED(0), pos_NED(1), pos_NED(2),
                             pos_ENU(0), pos_ENU(1), pos_ENU(2));
    }

    void twist_cb(const geometry_msgs::msg::TwistStamped::SharedPtr msg)
    {
        const Eigen::Vector3d vel_W(
            msg->twist.linear.x,
            msg->twist.linear.y,
            msg->twist.linear.z);
        const Eigen::Vector3d angular_W(
            msg->twist.angular.x,
            msg->twist.angular.y,
            msg->twist.angular.z);

        if (!vel_W.allFinite() || !angular_W.allFinite())
        {
            RCLCPP_WARN_THROTTLE(get_logger(), *get_clock(), 1000, "Ignoring invalid Xingying twist sample");
            return;
        }

        current_vel_NED_ = R_W_N_ * vel_W;
        current_angular_vel_NED_ = R_Flu_Frd_ * angular_W;
        rclcpp::Time stamp(msg->header.stamp);
        if (stamp.nanoseconds() == 0)
        {
            stamp = now();
        }
        publish_vel_outputs(stamp);
    }

    void timesync_cb(const px4_msgs::msg::TimesyncStatus::SharedPtr msg)
    {
        last_px4_timestamp_us_ = msg->timestamp;
        estimated_time_offset_us_ = msg->estimated_offset;
        has_timesync_ = true;
    }

    uint64_t ros_time_to_px4_us(const rclcpp::Time &stamp) const
    {
        const int64_t ros_us = stamp.nanoseconds() / 1000LL;
        if (!has_timesync_)
        {
            return static_cast<uint64_t>(std::max<int64_t>(0, ros_us));
        }

        const int64_t px4_us = ros_us + estimated_time_offset_us_;
        return static_cast<uint64_t>(std::max<int64_t>(0, px4_us));
    }

    void publish_pose_ned(const std_msgs::msg::Header &header,
                          const rclcpp::Time &stamp,
                          const Eigen::Vector3d &pos_NED,
                          const tf2::Quaternion &quat_NED)
    {
        geometry_msgs::msg::PoseStamped pose_ned;
        pose_ned.header = header;
        pose_ned.header.stamp = stamp;
        pose_ned.header.frame_id = "px4_ned";
        pose_ned.pose.position.x = pos_NED(0);
        pose_ned.pose.position.y = pos_NED(1);
        pose_ned.pose.position.z = pos_NED(2);
        pose_ned.pose.orientation.x = quat_NED.x();
        pose_ned.pose.orientation.y = quat_NED.y();
        pose_ned.pose.orientation.z = quat_NED.z();
        pose_ned.pose.orientation.w = quat_NED.w();
        pose_ned_pub_->publish(pose_ned);
    }

    void publish_pose_enu(const rclcpp::Time &stamp,
                          const Eigen::Vector3d &pos_ENU,
                          const tf2::Quaternion &quat_ENU)
    {
        geometry_msgs::msg::PoseStamped pose_enu;
        pose_enu.header.stamp = stamp;
        pose_enu.header.frame_id = "map";
        pose_enu.pose.position.x = pos_ENU(0);
        pose_enu.pose.position.y = pos_ENU(1);
        pose_enu.pose.position.z = pos_ENU(2);
        pose_enu.pose.orientation.x = quat_ENU.x();
        pose_enu.pose.orientation.y = quat_ENU.y();
        pose_enu.pose.orientation.z = quat_ENU.z();
        pose_enu.pose.orientation.w = quat_ENU.w();
        pose_enu_pub_->publish(pose_enu);
        if (publish_mavros_vision_pose_ && mavros_vision_pose_pub_)
        {
            mavros_vision_pose_pub_->publish(pose_enu);
        }
        if (publish_mavros_mocap_pose_ && mavros_mocap_pose_pub_)
        {
            mavros_mocap_pose_pub_->publish(pose_enu);
        }
    }

    void publish_vel_outputs(const rclcpp::Time &stamp)
    {
        const Eigen::Vector3d vel_ENU = R_W_N_.transpose() * current_vel_NED_;

        geometry_msgs::msg::TwistStamped vel_ned;
        vel_ned.header.stamp = stamp;
        vel_ned.header.frame_id = "px4_ned";
        vel_ned.twist.linear.x = current_vel_NED_(0);
        vel_ned.twist.linear.y = current_vel_NED_(1);
        vel_ned.twist.linear.z = current_vel_NED_(2);
        vel_ned.twist.angular.x = current_angular_vel_NED_(0);
        vel_ned.twist.angular.y = current_angular_vel_NED_(1);
        vel_ned.twist.angular.z = current_angular_vel_NED_(2);
        vel_ned_pub_->publish(vel_ned);

        geometry_msgs::msg::TwistStamped vel_enu;
        vel_enu.header.stamp = stamp;
        vel_enu.header.frame_id = "map";
        vel_enu.twist.linear.x = vel_ENU(0);
        vel_enu.twist.linear.y = vel_ENU(1);
        vel_enu.twist.linear.z = vel_ENU(2);
        vel_enu_pub_->publish(vel_enu);

        if (publish_mavros_vision_speed_ && mavros_vision_speed_pub_)
        {
            geometry_msgs::msg::TwistWithCovarianceStamped vel_cov;
            vel_cov.header = vel_enu.header;
            vel_cov.twist.twist.linear = vel_enu.twist.linear;
            vel_cov.twist.twist.angular.x = 0.0;
            vel_cov.twist.twist.angular.y = 0.0;
            vel_cov.twist.twist.angular.z = 0.0;
            vel_cov.twist.covariance[0] = ev_velocity_variance_;
            vel_cov.twist.covariance[7] = ev_velocity_variance_;
            vel_cov.twist.covariance[14] = ev_velocity_variance_;
            mavros_vision_speed_pub_->publish(vel_cov);
        }
    }

    void publish_visual_odom(const rclcpp::Time &stamp,
                             const Eigen::Vector3d &pos_NED,
                             const tf2::Quaternion &quat_NED)
    {
        if (!publish_visual_odometry_)
        {
            return;
        }

        px4_msgs::msg::VehicleOdometry odom;
        odom.timestamp = has_timesync_
                             ? last_px4_timestamp_us_
                             : static_cast<uint64_t>(now().nanoseconds() / 1000ULL);
        odom.timestamp_sample = ros_time_to_px4_us(stamp);
        odom.pose_frame = px4_msgs::msg::VehicleOdometry::POSE_FRAME_NED;
        odom.position[0] = static_cast<float>(pos_NED(0));
        odom.position[1] = static_cast<float>(pos_NED(1));
        odom.position[2] = static_cast<float>(pos_NED(2));
        odom.q[0] = static_cast<float>(quat_NED.w());
        odom.q[1] = static_cast<float>(quat_NED.x());
        odom.q[2] = static_cast<float>(quat_NED.y());
        odom.q[3] = static_cast<float>(quat_NED.z());
        odom.velocity_frame = px4_msgs::msg::VehicleOdometry::VELOCITY_FRAME_NED;
        odom.velocity[0] = static_cast<float>(current_vel_NED_(0));
        odom.velocity[1] = static_cast<float>(current_vel_NED_(1));
        odom.velocity[2] = static_cast<float>(current_vel_NED_(2));
        odom.angular_velocity[0] = NAN;
        odom.angular_velocity[1] = NAN;
        odom.angular_velocity[2] = NAN;
        for (int i = 0; i < 3; i++)
        {
            odom.position_variance[i] = static_cast<float>(ev_position_variance_);
            odom.orientation_variance[i] = static_cast<float>(ev_orientation_variance_);
            odom.velocity_variance[i] = static_cast<float>(ev_velocity_variance_);
        }
        odom.reset_counter = 0;
        odom.quality = static_cast<int8_t>(std::clamp(ev_quality_, 0, 100));
        visual_odom_pub_->publish(odom);
    }

    std::string pose_topic_;
    std::string twist_topic_;
    std::string visual_odometry_topic_;
    std::string mavros_vision_pose_topic_;
    std::string mavros_mocap_pose_topic_;
    std::string mavros_vision_speed_topic_;
    bool estimate_velocity_from_pose_{true};
    bool publish_visual_odometry_{true};
    bool publish_mavros_vision_pose_{true};
    bool publish_mavros_mocap_pose_{true};
    bool publish_mavros_vision_speed_{true};
    bool last_pose_valid_{false};
    bool has_timesync_{false};
    int64_t estimated_time_offset_us_{0};
    uint64_t last_px4_timestamp_us_{0};
    double ev_position_variance_{0.0025};
    double ev_orientation_variance_{0.01};
    double ev_velocity_variance_{0.01};
    int ev_quality_{100};
    rclcpp::Time last_pose_stamp_{0, 0, RCL_ROS_TIME};

    Eigen::Vector3d origin_W_{Eigen::Vector3d::Zero()};
    Eigen::Matrix3d R_W_N_{Eigen::Matrix3d::Identity()};
    Eigen::Matrix3d R_Flu_Frd_{Eigen::Matrix3d::Identity()};
    Eigen::Vector3d last_pos_ENU_{Eigen::Vector3d::Zero()};
    Eigen::Matrix3d R_calib_raw_{Eigen::Matrix3d::Identity()};
    Eigen::Vector3d current_pos_NED_{Eigen::Vector3d::Zero()};
    Eigen::Vector3d current_vel_NED_{Eigen::Vector3d::Zero()};
    Eigen::Vector3d current_angular_vel_NED_{Eigen::Vector3d::Zero()};
    Eigen::Vector3d last_pos_NED_{Eigen::Vector3d::Zero()};
    tf2::Quaternion current_quat_NED_{0.0, 0.0, 0.0, 1.0};

    rclcpp::Subscription<geometry_msgs::msg::PoseStamped>::SharedPtr pose_sub_;
    rclcpp::Subscription<geometry_msgs::msg::TwistStamped>::SharedPtr twist_sub_;
    rclcpp::Subscription<px4_msgs::msg::TimesyncStatus>::SharedPtr timesync_sub_;
    rclcpp::Publisher<geometry_msgs::msg::PoseStamped>::SharedPtr pose_ned_pub_;
    rclcpp::Publisher<geometry_msgs::msg::TwistStamped>::SharedPtr vel_ned_pub_;
    rclcpp::Publisher<geometry_msgs::msg::PoseStamped>::SharedPtr pose_enu_pub_;
    rclcpp::Publisher<geometry_msgs::msg::PoseStamped>::SharedPtr mavros_vision_pose_pub_;
    rclcpp::Publisher<geometry_msgs::msg::PoseStamped>::SharedPtr mavros_mocap_pose_pub_;
    rclcpp::Publisher<geometry_msgs::msg::TwistStamped>::SharedPtr vel_enu_pub_;
    rclcpp::Publisher<geometry_msgs::msg::TwistWithCovarianceStamped>::SharedPtr mavros_vision_speed_pub_;
    rclcpp::Publisher<px4_msgs::msg::VehicleOdometry>::SharedPtr visual_odom_pub_;
};

int main(int argc, char **argv)
{
    rclcpp::init(argc, argv);
    rclcpp::spin(std::make_shared<XingyingTransformNode>());
    rclcpp::shutdown();
    return 0;
}
