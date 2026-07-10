#include "trajectory_generator/model_predictive_control.h"

#include <Eigen/Eigen>
#include <algorithm>
#include <chrono>
#include <cmath>
#include <iomanip>
#include <iostream>
#include <limits>
#include <memory>
#include <string>
#include <vector>

#include <mavros_msgs/msg/attitude_target.hpp>
#include <mavros_msgs/msg/state.hpp>
#include <mavros_msgs/srv/command_bool.hpp>
#include <mavros_msgs/srv/set_mode.hpp>
#include <geometry_msgs/msg/point_stamped.hpp>
#include <geometry_msgs/msg/pose_stamped.hpp>
#include <geometry_msgs/msg/twist_stamped.hpp>
#include <nav_msgs/msg/odometry.hpp>
#include <rclcpp/rclcpp.hpp>
#include <tf2/LinearMath/Matrix3x3.h>
#include <tf2/LinearMath/Quaternion.h>

using namespace std::chrono_literals;

namespace
{
struct AxisCase
{
    std::string name;
    Eigen::Vector3d offset;
};

struct AxisResult
{
    AxisCase test_case;
    Eigen::Vector3d start{Eigen::Vector3d::Zero()};
    Eigen::Vector3d end{Eigen::Vector3d::Zero()};
    Eigen::Vector3d delta{Eigen::Vector3d::Zero()};
    double direction_score{0.0};
    bool pass{false};
};

struct HoverResult
{
    Eigen::Vector3d start{Eigen::Vector3d::Zero()};
    Eigen::Vector3d end{Eigen::Vector3d::Zero()};
    Eigen::Vector3d error{Eigen::Vector3d::Zero()};
    double max_abs_z_error{0.0};
    double max_xy_radius{0.0};
    bool pass{false};
};

ReferenceTrajectory make_reference(const Eigen::Vector3d &target_pos)
{
    ReferenceTrajectory ref(20, 0.04);
    for (int i = 0; i < ref.N; ++i)
    {
        ref.setPoint(i, target_pos, Eigen::Vector3d::Zero(), Eigen::Vector3d::Zero());
    }
    return ref;
}

ReferenceTrajectory make_ramp_reference(const Eigen::Vector3d &from,
                                        const Eigen::Vector3d &to,
                                        double elapsed_s,
                                        double duration_s)
{
    ReferenceTrajectory ref(20, 0.04);
    const double safe_duration = std::max(1e-3, duration_s);
    const Eigen::Vector3d velocity = (to - from) / safe_duration;
    for (int i = 0; i < ref.N; ++i)
    {
        const double t = elapsed_s + static_cast<double>(i) * ref.dt;
        const double alpha = std::clamp(t / safe_duration, 0.0, 1.0);
        const Eigen::Vector3d position = from + alpha * (to - from);
        const Eigen::Vector3d point_velocity = (alpha >= 1.0) ? Eigen::Vector3d::Zero() : velocity;
        ref.setPoint(i, position, point_velocity, Eigen::Vector3d::Zero());
    }
    return ref;
}
} // namespace

class MpcAxisSitlNode : public rclcpp::Node
{
public:
    MpcAxisSitlNode() : Node("mpc_axis_sitl_node")
    {
        offset_m_ = declare_parameter<double>("offset_m", 0.1);
        hold_z_ = declare_parameter<double>("hold_z", 0.8);
        case_duration_s_ = declare_parameter<double>("case_duration_s", 2.0);
        settle_s_ = declare_parameter<double>("settle_s", 1.0);
        rate_hz_ = declare_parameter<double>("rate_hz", 50.0);
        warmup_s_ = declare_parameter<double>("warmup_s", 3.0);
        pre_arm_wait_s_ = declare_parameter<double>("pre_arm_wait_s", 3.0);
        takeoff_s_ = declare_parameter<double>("takeoff_s", 4.0);
        hover_eval_s_ = declare_parameter<double>("hover_eval_s", 5.0);
        hover_z_tolerance_m_ = declare_parameter<double>("hover_z_tolerance_m", 0.10);
        hover_xy_tolerance_m_ = declare_parameter<double>("hover_xy_tolerance_m", 0.20);
        hover_thrust_norm_ = declare_parameter<double>("hover_thrust_norm", 0.48);
        min_thrust_norm_ = declare_parameter<double>("min_thrust_norm", 0.10);
        max_thrust_norm_ = declare_parameter<double>("max_thrust_norm", 0.65);
        rate_limit_ = declare_parameter<double>("rate_limit", 0.20);
        flip_body_rate_x_ = declare_parameter<bool>("flip_body_rate_x", false);
        flip_body_rate_y_ = declare_parameter<bool>("flip_body_rate_y", false);
        flip_body_rate_z_ = declare_parameter<bool>("flip_body_rate_z", false);
        complex_cases_ = declare_parameter<bool>("complex_cases", false);
        include_negative_cases_ = declare_parameter<bool>("include_negative_cases", false);
        min_direction_score_ = declare_parameter<double>("min_direction_score", 0.01);
        test_mode_ = declare_parameter<std::string>("test_mode", "axis");
        selected_case_ = declare_parameter<std::string>("selected_case", "");

        state_sub_ = create_subscription<mavros_msgs::msg::State>(
            "/mavros/state", rclcpp::QoS(20).reliable(),
            [this](const mavros_msgs::msg::State::SharedPtr msg) {
                state_ = *msg;
                state_received_ = true;
            });

        odom_sub_ = create_subscription<nav_msgs::msg::Odometry>(
            "/mavros/local_position/odom", rclcpp::SensorDataQoS(),
            [this](const nav_msgs::msg::Odometry::SharedPtr msg) {
                pos_(0) = msg->pose.pose.position.x;
                pos_(1) = msg->pose.pose.position.y;
                pos_(2) = msg->pose.pose.position.z;
                vel_(0) = msg->twist.twist.linear.x;
                vel_(1) = msg->twist.twist.linear.y;
                vel_(2) = msg->twist.twist.linear.z;

                tf2::Quaternion q(
                    msg->pose.pose.orientation.x,
                    msg->pose.pose.orientation.y,
                    msg->pose.pose.orientation.z,
                    msg->pose.pose.orientation.w);
                tf2::Matrix3x3(q).getRPY(euler_(0), euler_(1), euler_(2));
                odom_received_ = true;
            });

        attitude_pub_ = create_publisher<mavros_msgs::msg::AttitudeTarget>(
            "/mavros/setpoint_raw/attitude", 20);
        control_debug_pub_ = create_publisher<mavros_msgs::msg::AttitudeTarget>(
            "/mpc_minimal/control_input", 20);
        thrust_debug_pub_ = create_publisher<geometry_msgs::msg::PointStamped>(
            "/mpc_minimal/thrust", 20);
        real_pose_pub_ = create_publisher<geometry_msgs::msg::PoseStamped>(
            "/mpc_minimal/real_trajectory", 20);
        target_pose_pub_ = create_publisher<geometry_msgs::msg::PoseStamped>(
            "/mpc_minimal/target_trajectory", 20);
        real_vel_pub_ = create_publisher<geometry_msgs::msg::TwistStamped>(
            "/mpc_minimal/real_vel", 20);
        arm_client_ = create_client<mavros_msgs::srv::CommandBool>("/mavros/cmd/arming");
        mode_client_ = create_client<mavros_msgs::srv::SetMode>("/mavros/set_mode");
    }

    int run()
    {
        mpc_ = std::make_unique<MPCController>(shared_from_this());
        if (!wait_for_state())
        {
            return 2;
        }

        RCLCPP_INFO(get_logger(), "Warming up OFFBOARD setpoints");
        publish_reference_for(warmup_s_, Eigen::Vector3d(0.0, 0.0, 0.0));

        RCLCPP_INFO(get_logger(), "Waiting %.1f s for SITL pre-arm state to settle", pre_arm_wait_s_);
        publish_reference_for(pre_arm_wait_s_, Eigen::Vector3d(0.0, 0.0, 0.0));

        if (!set_mode("OFFBOARD") || !arm_with_retry(true, 5))
        {
            return 2;
        }

        if (test_mode_ == "hover")
        {
            return run_hover_test();
        }
        if (test_mode_ != "axis")
        {
            RCLCPP_ERROR(get_logger(), "Unknown test_mode '%s' (expected 'hover' or 'axis')", test_mode_.c_str());
            return 2;
        }

        RCLCPP_INFO(get_logger(), "Holding takeoff altitude %.2f m", hold_z_);
        ramp_reference_for(takeoff_s_, Eigen::Vector3d(0.0, 0.0, 0.0), Eigen::Vector3d(0.0, 0.0, hold_z_));
        publish_reference_for(3.0, Eigen::Vector3d(0.0, 0.0, hold_z_));

        std::vector<AxisCase> cases = {
            {"+x", Eigen::Vector3d(offset_m_, 0.0, 0.0)},
            {"+y", Eigen::Vector3d(0.0, offset_m_, 0.0)},
        };
        if (include_negative_cases_)
        {
            cases.insert(cases.end(), {
                {"-x", Eigen::Vector3d(-offset_m_, 0.0, 0.0)},
                {"-y", Eigen::Vector3d(0.0, -offset_m_, 0.0)},
            });
        }
        if (complex_cases_)
        {
            cases.insert(cases.end(), {
                {"+x+y", Eigen::Vector3d(offset_m_, offset_m_, 0.0)},
                {"+x-y", Eigen::Vector3d(offset_m_, -offset_m_, 0.0)},
                {"-x+y", Eigen::Vector3d(-offset_m_, offset_m_, 0.0)},
                {"-x-y", Eigen::Vector3d(-offset_m_, -offset_m_, 0.0)},
                {"+x+y+z", Eigen::Vector3d(offset_m_, offset_m_, offset_m_ * 0.5)},
                {"-x+y-z", Eigen::Vector3d(-offset_m_, offset_m_, -offset_m_ * 0.5)},
            });
        }
        if (!selected_case_.empty())
        {
            std::vector<AxisCase> filtered;
            std::copy_if(cases.begin(), cases.end(), std::back_inserter(filtered), [this](const AxisCase &axis_case) {
                return axis_case.name == selected_case_;
            });
            if (filtered.empty())
            {
                RCLCPP_ERROR(get_logger(), "selected_case '%s' not found", selected_case_.c_str());
                return 2;
            }
            cases = filtered;
        }

        std::vector<AxisResult> results;
        for (const auto &test_case : cases)
        {
            publish_reference_for(settle_s_, Eigen::Vector3d(0.0, 0.0, hold_z_));
            AxisResult result;
            result.test_case = test_case;
            result.start = pos_;

            const Eigen::Vector3d target(test_case.offset(0),
                                         test_case.offset(1),
                                         hold_z_);
            RCLCPP_INFO(get_logger(), "Axis case %s: ramp [0.00 0.00 %.2f] -> [%.2f %.2f %.2f] over %.1f s",
                        test_case.name.c_str(), hold_z_,
                        target(0), target(1), target(2), case_duration_s_);
            ramp_reference_for(case_duration_s_, Eigen::Vector3d(0.0, 0.0, hold_z_), target);
            result.end = pos_;
            result.delta = result.end - result.start;

            const Eigen::Vector3d horizontal_offset(test_case.offset(0), test_case.offset(1), 0.0);
            const Eigen::Vector3d horizontal_delta(result.delta(0), result.delta(1), 0.0);
            result.direction_score = horizontal_offset.dot(horizontal_delta);

            if (std::abs(test_case.offset(0)) > 1e-6 && std::abs(test_case.offset(1)) <= 1e-6)
            {
                result.pass = (test_case.offset(0) > 0.0) ? result.delta(0) > 0.0 : result.delta(0) < 0.0;
            }
            else if (std::abs(test_case.offset(1)) > 1e-6 && std::abs(test_case.offset(0)) <= 1e-6)
            {
                result.pass = (test_case.offset(1) > 0.0) ? result.delta(1) > 0.0 : result.delta(1) < 0.0;
            }
            else
            {
                result.pass = result.direction_score > min_direction_score_;
            }
            results.push_back(result);
        }

        publish_reference_for(1.0, Eigen::Vector3d(pos_(0), pos_(1), hold_z_));
        print_results(results);
        return std::all_of(results.begin(), results.end(), [](const AxisResult &r) { return r.pass; }) ? 0 : 3;
    }

private:
    bool wait_for_state()
    {
        rclcpp::Rate rate(20);
        const auto start = now();
        while (rclcpp::ok() && (now() - start).seconds() < 20.0)
        {
            rclcpp::spin_some(shared_from_this());
            if (state_received_ && odom_received_ && state_.connected)
            {
                RCLCPP_INFO(get_logger(), "MAVROS connected, odom ready: pos=[%.3f %.3f %.3f]",
                            pos_(0), pos_(1), pos_(2));
                return true;
            }
            rate.sleep();
        }

        RCLCPP_ERROR(get_logger(), "Timed out waiting for MAVROS connection and local odom");
        return false;
    }

    bool set_mode(const std::string &mode)
    {
        if (!mode_client_->wait_for_service(5s))
        {
            RCLCPP_ERROR(get_logger(), "MAVROS set_mode service unavailable");
            return false;
        }

        auto req = std::make_shared<mavros_msgs::srv::SetMode::Request>();
        req->base_mode = 0;
        req->custom_mode = mode;
        auto future = mode_client_->async_send_request(req);
        const auto ret = rclcpp::spin_until_future_complete(shared_from_this(), future, 5s);
        if (ret != rclcpp::FutureReturnCode::SUCCESS || !future.get()->mode_sent)
        {
            RCLCPP_ERROR(get_logger(), "Failed to set mode %s", mode.c_str());
            return false;
        }
        RCLCPP_INFO(get_logger(), "Mode request sent: %s", mode.c_str());
        return true;
    }

    bool arm(bool value)
    {
        if (!arm_client_->wait_for_service(5s))
        {
            RCLCPP_ERROR(get_logger(), "MAVROS arming service unavailable");
            return false;
        }

        auto req = std::make_shared<mavros_msgs::srv::CommandBool::Request>();
        req->value = value;
        auto future = arm_client_->async_send_request(req);
        const auto ret = rclcpp::spin_until_future_complete(shared_from_this(), future, 5s);
        if (ret != rclcpp::FutureReturnCode::SUCCESS || !future.get()->success)
        {
            RCLCPP_ERROR(get_logger(), "Failed to set arm=%s, state: connected=%s armed=%s mode=%s system_status=%u",
                         value ? "true" : "false",
                         state_.connected ? "true" : "false",
                         state_.armed ? "true" : "false",
                         state_.mode.c_str(),
                         state_.system_status);
            return false;
        }
        RCLCPP_INFO(get_logger(), "Arm request accepted: %s", value ? "true" : "false");
        return true;
    }

    bool arm_with_retry(bool value, int attempts)
    {
        for (int i = 1; i <= attempts; ++i)
        {
            publish_reference_for(0.5, Eigen::Vector3d(0.0, 0.0, 0.0));
            RCLCPP_INFO(get_logger(), "Arm attempt %d/%d", i, attempts);
            if (arm(value))
            {
                return true;
            }
            publish_reference_for(1.0, Eigen::Vector3d(0.0, 0.0, 0.0));
        }
        return false;
    }

    int run_hover_test()
    {
        const Eigen::Vector3d origin = Eigen::Vector3d::Zero();
        const Eigen::Vector3d target(0.0, 0.0, hold_z_);
        HoverResult result;
        result.start = pos_;

        RCLCPP_INFO(get_logger(), "Hover test: ramp [0 0 0] -> [0 0 %.2f] over %.1f s", hold_z_, takeoff_s_);
        ramp_reference_for(takeoff_s_, origin, target);

        RCLCPP_INFO(get_logger(), "Hover test: holding [0 0 %.2f] for %.1f s", hold_z_, hover_eval_s_);
        rclcpp::Rate rate(rate_hz_);
        const auto start = now();
        while (rclcpp::ok() && (now() - start).seconds() < hover_eval_s_)
        {
            rclcpp::spin_some(shared_from_this());
            publish_control(target);
            const Eigen::Vector3d err = pos_ - target;
            result.max_abs_z_error = std::max(result.max_abs_z_error, std::abs(err(2)));
            result.max_xy_radius = std::max(result.max_xy_radius, std::hypot(err(0), err(1)));
            rate.sleep();
        }

        result.end = pos_;
        result.error = result.end - target;
        result.pass = result.max_abs_z_error <= hover_z_tolerance_m_ &&
                      result.max_xy_radius <= hover_xy_tolerance_m_;
        print_hover_result(result);
        publish_reference_for(1.0, target);
        return result.pass ? 0 : 3;
    }

    void ramp_reference_for(double duration_s, const Eigen::Vector3d &from, const Eigen::Vector3d &to)
    {
        rclcpp::Rate rate(rate_hz_);
        const auto start = now();
        while (rclcpp::ok() && (now() - start).seconds() < duration_s)
        {
            rclcpp::spin_some(shared_from_this());
            const double elapsed_s = (now() - start).seconds();
            publish_control(make_ramp_reference(from, to, elapsed_s, duration_s));
            rate.sleep();
        }
    }

    void publish_reference_for(double duration_s, const Eigen::Vector3d &target)
    {
        rclcpp::Rate rate(rate_hz_);
        const auto start = now();
        while (rclcpp::ok() && (now() - start).seconds() < duration_s)
        {
            rclcpp::spin_some(shared_from_this());
            publish_control(target);
            rate.sleep();
        }
    }

    void publish_control(const Eigen::Vector3d &target)
    {
        publish_control(make_reference(target));
    }

    void publish_control(const ReferenceTrajectory &reference)
    {
        double thrust = mpc_->mass_ * mpc_->g_;
        Eigen::Vector3d body_rate = Eigen::Vector3d::Zero();

        try
        {
            mpc_->setReferenceTrajectory(reference);
            mpc_->computeControl(pos_, vel_, euler_, thrust, body_rate);
        }
        catch (const std::exception &e)
        {
            RCLCPP_WARN_THROTTLE(get_logger(), *get_clock(), 1000, "MPC failed: %s", e.what());
        }

        mavros_msgs::msg::AttitudeTarget msg;
        msg.header.stamp = now();
        msg.type_mask = mavros_msgs::msg::AttitudeTarget::IGNORE_ATTITUDE;
        const double hover_n = std::max(1e-3, mpc_->mass_ * mpc_->g_);
        const double thrust_ratio = (thrust / hover_n) * hover_thrust_norm_;
        const double thrust_clamped = std::clamp(thrust_ratio, min_thrust_norm_, max_thrust_norm_);
        msg.thrust = static_cast<float>(thrust_clamped);
        const double body_rate_x = flip_body_rate_x_ ? -body_rate(0) : body_rate(0);
        const double body_rate_y = flip_body_rate_y_ ? -body_rate(1) : body_rate(1);
        const double body_rate_z = flip_body_rate_z_ ? -body_rate(2) : body_rate(2);
        msg.body_rate.x = std::clamp(body_rate_x, -rate_limit_, rate_limit_);
        msg.body_rate.y = std::clamp(body_rate_y, -rate_limit_, rate_limit_);
        msg.body_rate.z = std::clamp(body_rate_z, -rate_limit_, rate_limit_);
        attitude_pub_->publish(msg);
        publish_debug(reference, thrust, thrust_ratio, thrust_clamped, msg);
    }

    void publish_debug(const ReferenceTrajectory &reference,
                       double thrust,
                       double thrust_ratio,
                       double thrust_clamped,
                       const mavros_msgs::msg::AttitudeTarget &attitude_target)
    {
        const auto stamp = attitude_target.header.stamp;
        const auto &target = reference.getPoint(0);

        geometry_msgs::msg::PoseStamped real_pose;
        real_pose.header.stamp = stamp;
        real_pose.header.frame_id = "map";
        real_pose.pose.position.x = pos_(0);
        real_pose.pose.position.y = pos_(1);
        real_pose.pose.position.z = pos_(2);
        tf2::Quaternion q;
        q.setRPY(euler_(0), euler_(1), euler_(2));
        real_pose.pose.orientation.x = q.x();
        real_pose.pose.orientation.y = q.y();
        real_pose.pose.orientation.z = q.z();
        real_pose.pose.orientation.w = q.w();
        real_pose_pub_->publish(real_pose);

        geometry_msgs::msg::PoseStamped target_pose;
        target_pose.header.stamp = stamp;
        target_pose.header.frame_id = "map";
        target_pose.pose.position.x = target.position(0);
        target_pose.pose.position.y = target.position(1);
        target_pose.pose.position.z = target.position(2);
        target_pose.pose.orientation.w = 1.0;
        target_pose_pub_->publish(target_pose);

        geometry_msgs::msg::TwistStamped real_vel;
        real_vel.header.stamp = stamp;
        real_vel.header.frame_id = "map";
        real_vel.twist.linear.x = vel_(0);
        real_vel.twist.linear.y = vel_(1);
        real_vel.twist.linear.z = vel_(2);
        real_vel_pub_->publish(real_vel);

        geometry_msgs::msg::PointStamped thrust_msg;
        thrust_msg.header.stamp = stamp;
        thrust_msg.header.frame_id = "mpc_minimal";
        thrust_msg.point.x = thrust;
        thrust_msg.point.y = thrust_ratio;
        thrust_msg.point.z = thrust_clamped;
        thrust_debug_pub_->publish(thrust_msg);

        control_debug_pub_->publish(attitude_target);
    }

    void print_results(const std::vector<AxisResult> &results) const
    {
        std::cout << "\nSITL axis displacement test\n";
        std::cout << std::left << std::setw(8) << "case"
                  << std::right << std::setw(12) << "dx"
                  << std::setw(12) << "dy"
                  << std::setw(12) << "dz"
                  << std::setw(12) << "dot_xy"
                  << std::setw(10) << "result"
                  << "\n";

        for (const auto &result : results)
        {
            std::cout << std::left << std::setw(8) << result.test_case.name
                      << std::right << std::fixed << std::setprecision(4)
                      << std::setw(12) << result.delta(0)
                      << std::setw(12) << result.delta(1)
                      << std::setw(12) << result.delta(2)
                      << std::setw(12) << result.direction_score
                      << std::setw(10) << (result.pass ? "PASS" : "FAIL")
                      << "\n";
        }
    }

    void print_hover_result(const HoverResult &result) const
    {
        std::cout << "\nSITL origin hover test\n";
        std::cout << "target = [0.0000, 0.0000, " << std::fixed << std::setprecision(4) << hold_z_ << "]\n";
        std::cout << "start  = [" << result.start(0) << ", " << result.start(1) << ", " << result.start(2) << "]\n";
        std::cout << "end    = [" << result.end(0) << ", " << result.end(1) << ", " << result.end(2) << "]\n";
        std::cout << "error  = [" << result.error(0) << ", " << result.error(1) << ", " << result.error(2) << "]\n";
        std::cout << "max_abs_z_error = " << result.max_abs_z_error << "\n";
        std::cout << "max_xy_radius   = " << result.max_xy_radius << "\n";
        std::cout << "result          = " << (result.pass ? "PASS" : "FAIL") << "\n";
    }

    rclcpp::Subscription<mavros_msgs::msg::State>::SharedPtr state_sub_;
    rclcpp::Subscription<nav_msgs::msg::Odometry>::SharedPtr odom_sub_;
    rclcpp::Publisher<mavros_msgs::msg::AttitudeTarget>::SharedPtr attitude_pub_;
    rclcpp::Publisher<mavros_msgs::msg::AttitudeTarget>::SharedPtr control_debug_pub_;
    rclcpp::Publisher<geometry_msgs::msg::PointStamped>::SharedPtr thrust_debug_pub_;
    rclcpp::Publisher<geometry_msgs::msg::PoseStamped>::SharedPtr real_pose_pub_;
    rclcpp::Publisher<geometry_msgs::msg::PoseStamped>::SharedPtr target_pose_pub_;
    rclcpp::Publisher<geometry_msgs::msg::TwistStamped>::SharedPtr real_vel_pub_;
    rclcpp::Client<mavros_msgs::srv::CommandBool>::SharedPtr arm_client_;
    rclcpp::Client<mavros_msgs::srv::SetMode>::SharedPtr mode_client_;

    mavros_msgs::msg::State state_;
    bool state_received_{false};
    bool odom_received_{false};
    Eigen::Vector3d pos_{Eigen::Vector3d::Zero()};
    Eigen::Vector3d vel_{Eigen::Vector3d::Zero()};
    Eigen::Vector3d euler_{Eigen::Vector3d::Zero()};
    std::unique_ptr<MPCController> mpc_;

    double offset_m_{0.1};
    double hold_z_{0.8};
    double case_duration_s_{2.0};
    double settle_s_{1.0};
    double rate_hz_{50.0};
    double warmup_s_{3.0};
    double pre_arm_wait_s_{3.0};
    double takeoff_s_{4.0};
    double hover_eval_s_{5.0};
    double hover_z_tolerance_m_{0.10};
    double hover_xy_tolerance_m_{0.20};
    double hover_thrust_norm_{0.48};
    double min_thrust_norm_{0.10};
    double max_thrust_norm_{0.65};
    double rate_limit_{0.20};
    bool flip_body_rate_x_{false};
    bool flip_body_rate_y_{false};
    bool flip_body_rate_z_{false};
    bool complex_cases_{false};
    bool include_negative_cases_{false};
    double min_direction_score_{0.01};
    std::string test_mode_{"axis"};
    std::string selected_case_;
};

int main(int argc, char **argv)
{
    rclcpp::init(argc, argv);
    auto node = std::make_shared<MpcAxisSitlNode>();
    const int ret = node->run();
    rclcpp::shutdown();
    return ret;
}
