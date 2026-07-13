#include <algorithm>
#include <chrono>
#include <cmath>
#include <memory>
#include <string>

#include <Eigen/Geometry>
#include <mavros_msgs/msg/attitude_target.hpp>
#include <mavros_msgs/msg/state.hpp>
#include <mavros_msgs/srv/param_set_v2.hpp>
#include <mavros_msgs/srv/set_mode.hpp>
#include <nav_msgs/msg/odometry.hpp>
#include <rclcpp/rclcpp.hpp>
#include <rcl_interfaces/msg/parameter_type.hpp>

#include "trajectory_generator/communication_module.h"
#include "trajectory_generator/coordinate_transform.h"
#include "trajectory_generator/model_predictive_control.h"
#include "trajectory_generator/planner.h"

namespace
{
ReferenceTrajectory makeHold(const Eigen::Vector3d &position)
{
    ReferenceTrajectory reference(20, 0.04);
    for (int i = 0; i < reference.N; ++i)
    {
        reference.setPoint(i, position, Eigen::Vector3d::Zero(), Eigen::Vector3d::Zero());
    }
    return reference;
}

ReferenceTrajectory makeReference(planner &trajectory, double elapsed)
{
    ReferenceTrajectory reference(20, 0.04);
    const double total_time = trajectory.time.sum();

    for (int i = 0; i < reference.N; ++i)
    {
        const double sample_time = std::clamp(elapsed + i * reference.dt, 0.0, total_time);
        double accumulated = 0.0;
        int segment = static_cast<int>(trajectory.time.size()) - 1;
        double local_time = trajectory.time(segment);

        for (Eigen::Index j = 0; j < trajectory.time.size(); ++j)
        {
            if (sample_time <= accumulated + trajectory.time(j))
            {
                segment = static_cast<int>(j);
                local_time = sample_time - accumulated;
                break;
            }
            accumulated += trajectory.time(j);
        }

        reference.setPoint(
            i,
            trajectory.getPosPoly(trajectory.poly_coeff, segment, local_time),
            trajectory.getVelPoly(trajectory.poly_coeff, segment, local_time),
            trajectory.getAccPoly(trajectory.poly_coeff, segment, local_time));
    }
    return reference;
}

Eigen::Vector3d quaternionToEuler(const Eigen::Quaterniond &q)
{
    const double sin_pitch = std::clamp(
        2.0 * (q.w() * q.y() - q.z() * q.x()), -1.0, 1.0);
    return Eigen::Vector3d(
        std::atan2(2.0 * (q.w() * q.x() + q.y() * q.z()),
                   1.0 - 2.0 * (q.x() * q.x() + q.y() * q.y())),
        std::asin(sin_pitch),
        std::atan2(2.0 * (q.w() * q.z() + q.x() * q.y()),
                   1.0 - 2.0 * (q.y() * q.y() + q.z() * q.z())));
}
}

class GazeboNmpcNode : public rclcpp::Node
{
public:
    GazeboNmpcNode()
        : Node("offboard_control")
    {
        odometry_topic_ = declare_parameter<std::string>(
            "odometry_topic", "/mavros/local_position/odom");
        control_rate_hz_ = declare_parameter<double>("control_rate_hz", 100.0);
        warmup_s_ = declare_parameter<double>("warmup_s", 2.0);
        hover_thrust_ = declare_parameter<double>("hover_thrust", 0.7284);
        min_thrust_ = declare_parameter<double>("min_thrust", 0.10);
        max_thrust_ = declare_parameter<double>("max_thrust", 0.82);
        body_rate_limit_ = declare_parameter<double>("body_rate_limit", 0.05);
    }

    bool initialize()
    {
        CommunicationTopics topics;
        topics.mavros_local_odometry = odometry_topic_;
        communication_ = std::make_unique<CommunicationModule>(*this, topics);
        communication_->start(
            [this](const mavros_msgs::msg::State &msg) { state_ = msg; },
            [this](const nav_msgs::msg::Odometry &msg) { odometryCallback(msg); });

        mpc_ = std::make_unique<MPCController>(shared_from_this());
        trajectory_ = std::make_shared<planner>(shared_from_this());
        trajectory_->getparam();
        if (!trajectory_->getparam_success())
        {
            RCLCPP_ERROR(get_logger(), "Failed to load trajectory parameters");
            return false;
        }
        trajectory_->poly_coeff = trajectory_->getcoeff();

        reference_pub_ = create_publisher<nav_msgs::msg::Odometry>(
            "/nmpc/reference", 10);

        mode_client_ = create_client<mavros_msgs::srv::SetMode>("/mavros/set_mode");
        param_client_ = create_client<mavros_msgs::srv::ParamSetV2>("/mavros/param/set");
        const double rate = std::max(1.0, control_rate_hz_);
        const auto period = std::chrono::duration_cast<std::chrono::nanoseconds>(
            std::chrono::duration<double>(1.0 / rate));
        timer_ = create_wall_timer(period, [this]() { controlStep(); });
        return true;
    }

private:
    void odometryCallback(const nav_msgs::msg::Odometry &msg)
    {
        position_ = Eigen::Vector3d(
            msg.pose.pose.position.x,
            msg.pose.pose.position.y,
            msg.pose.pose.position.z);
        const Eigen::Vector3d velocity_body(
            msg.twist.twist.linear.x,
            msg.twist.twist.linear.y,
            msg.twist.twist.linear.z);
        Eigen::Quaterniond orientation(
            msg.pose.pose.orientation.w,
            msg.pose.pose.orientation.x,
            msg.pose.pose.orientation.y,
            msg.pose.pose.orientation.z);
        odometry_received_ = position_.allFinite() && velocity_body.allFinite() &&
            orientation.coeffs().allFinite() && orientation.norm() > 1e-9;
        if (odometry_received_)
        {
            orientation_ = orientation.normalized();
            velocity_ = CoordinateTransform::bodyVectorToEnu(
                velocity_body, orientation_);
        }
    }

    void controlStep()
    {
        if (!communication_ || !mpc_ || !state_.connected || !odometry_received_)
        {
            return;
        }

        if (!hold_ready_)
        {
            hold_reference_ = makeHold(position_);
            hold_ready_ = true;
            warmup_start_ = now();
        }

        const bool active = state_.armed && state_.mode == "OFFBOARD";
        if (active && !trajectory_started_)
        {
            trajectory_start_ = now();
            trajectory_started_ = true;
        }

        const ReferenceTrajectory reference = active
            ? makeReference(*trajectory_, (now() - trajectory_start_).seconds())
            : hold_reference_;
        mpc_->setReferenceTrajectory(reference);
        publishReference(reference.getPoint(0));

        if (!active)
        {
            publishIdleTarget();
            if ((now() - warmup_start_).seconds() >= warmup_s_ &&
                (now() - last_request_).seconds() >= 1.0)
            {
                requestOffboardAndArm();
                last_request_ = now();
            }
            return;
        }

        double thrust = 0.0;
        Eigen::Vector3d body_rate = Eigen::Vector3d::Zero();
        mpc_->computeControl(
            position_, velocity_, quaternionToEuler(orientation_), thrust, body_rate);
        publishTarget(thrust, body_rate);

    }

    void publishIdleTarget()
    {
        mavros_msgs::msg::AttitudeTarget target;
        target.header.stamp = now();
        target.type_mask = mavros_msgs::msg::AttitudeTarget::IGNORE_ATTITUDE;
        target.thrust = static_cast<float>(min_thrust_);
        communication_->publishAttitudeTarget(target);
    }

    void publishTarget(double thrust, const Eigen::Vector3d &body_rate)
    {
        mavros_msgs::msg::AttitudeTarget target;
        target.header.stamp = now();
        target.type_mask = mavros_msgs::msg::AttitudeTarget::IGNORE_ATTITUDE;
        const double limit = std::max(0.0, body_rate_limit_);
        target.body_rate.x = std::clamp(body_rate.x(), -limit, limit);
        target.body_rate.y = std::clamp(body_rate.y(), -limit, limit);
        target.body_rate.z = std::clamp(body_rate.z(), -limit, limit);
        const double hover_force = std::max(1e-6, mpc_->mass_ * mpc_->g_);
        target.thrust = static_cast<float>(std::clamp(
            thrust / hover_force * hover_thrust_, min_thrust_, max_thrust_));
        communication_->publishAttitudeTarget(target);
    }

    void publishReference(const TrajectoryPoint &point)
    {
        nav_msgs::msg::Odometry msg;
        msg.header.stamp = now();
        msg.header.frame_id = "map";
        msg.child_frame_id = "reference";
        msg.pose.pose.position.x = point.position.x();
        msg.pose.pose.position.y = point.position.y();
        msg.pose.pose.position.z = point.position.z();
        msg.pose.pose.orientation.w = 1.0;
        msg.twist.twist.linear.x = point.velocity.x();
        msg.twist.twist.linear.y = point.velocity.y();
        msg.twist.twist.linear.z = point.velocity.z();
        reference_pub_->publish(msg);
    }

    void requestOffboardAndArm()
    {
        if (!sitl_parameters_ready_)
        {
            configureSitlParameters();
            return;
        }

        if (state_.mode != "OFFBOARD" && mode_client_->service_is_ready())
        {
            auto request = std::make_shared<mavros_msgs::srv::SetMode::Request>();
            request->custom_mode = "OFFBOARD";
            mode_client_->async_send_request(request);
            return;
        }
        if (state_.mode == "OFFBOARD" && !state_.armed)
        {
            communication_->requestArm(true);
        }
    }

    void configureSitlParameters()
    {
        if (sitl_parameters_requested_ || !param_client_->service_is_ready())
        {
            return;
        }

        sitl_parameters_requested_ = true;
        setSitlParameter("COM_ARM_WO_GPS", 1);
        setSitlParameter("CBRK_SUPPLY_CHK", 894281);
        setSitlParameter("NAV_DLL_ACT", 0);
    }

    void setSitlParameter(const std::string &name, std::int64_t value)
    {
        auto request = std::make_shared<mavros_msgs::srv::ParamSetV2::Request>();
        request->force_set = true;
        request->param_id = name;
        request->value.type = rcl_interfaces::msg::ParameterType::PARAMETER_INTEGER;
        request->value.integer_value = value;

        param_client_->async_send_request(
            request,
            [this, name](rclcpp::Client<mavros_msgs::srv::ParamSetV2>::SharedFuture future) {
                if (!future.get()->success)
                {
                    RCLCPP_ERROR(get_logger(), "Failed to set SITL parameter %s", name.c_str());
                    sitl_parameters_requested_ = false;
                    sitl_parameters_set_count_ = 0;
                    return;
                }

                ++sitl_parameters_set_count_;
                RCLCPP_INFO(get_logger(), "SITL parameter configured: %s", name.c_str());
                if (sitl_parameters_set_count_ == 3)
                {
                    sitl_parameters_ready_ = true;
                    RCLCPP_INFO(get_logger(), "SITL arming-check parameters are ready");
                }
            });
    }

    std::string odometry_topic_;
    double control_rate_hz_;
    double warmup_s_;
    double hover_thrust_;
    double min_thrust_;
    double max_thrust_;
    double body_rate_limit_;

    std::unique_ptr<CommunicationModule> communication_;
    std::unique_ptr<MPCController> mpc_;
    std::shared_ptr<planner> trajectory_;
    rclcpp::Client<mavros_msgs::srv::SetMode>::SharedPtr mode_client_;
    rclcpp::Client<mavros_msgs::srv::ParamSetV2>::SharedPtr param_client_;
    rclcpp::Publisher<nav_msgs::msg::Odometry>::SharedPtr reference_pub_;
    rclcpp::TimerBase::SharedPtr timer_;

    mavros_msgs::msg::State state_;
    Eigen::Vector3d position_{Eigen::Vector3d::Zero()};
    Eigen::Vector3d velocity_{Eigen::Vector3d::Zero()};
    Eigen::Quaterniond orientation_{Eigen::Quaterniond::Identity()};
    ReferenceTrajectory hold_reference_;
    rclcpp::Time warmup_start_{0, 0, RCL_ROS_TIME};
    rclcpp::Time trajectory_start_{0, 0, RCL_ROS_TIME};
    rclcpp::Time last_request_{0, 0, RCL_ROS_TIME};
    bool odometry_received_{false};
    bool hold_ready_{false};
    bool trajectory_started_{false};
    bool sitl_parameters_requested_{false};
    bool sitl_parameters_ready_{false};
    int sitl_parameters_set_count_{0};
};

int main(int argc, char **argv)
{
    rclcpp::init(argc, argv);
    auto node = std::make_shared<GazeboNmpcNode>();
    if (!node->initialize())
    {
        rclcpp::shutdown();
        return 1;
    }
    rclcpp::spin(node);
    rclcpp::shutdown();
    return 0;
}
