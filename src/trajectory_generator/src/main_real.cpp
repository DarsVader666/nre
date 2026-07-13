#include <algorithm>
#include <chrono>
#include <memory>

#include <mavros_msgs/msg/state.hpp>
#include <rclcpp/rclcpp.hpp>

#include "trajectory_generator/nmpc_node.h"
#include "trajectory_generator/planner.h"

namespace
{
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
}

class RealReferenceNode : public rclcpp::Node
{
public:
    explicit RealReferenceNode(std::shared_ptr<NmpcNode> controller)
        : Node("offboard_control"), controller_(std::move(controller))
    {
        state_sub_ = create_subscription<mavros_msgs::msg::State>(
            "/mavros/state", rclcpp::QoS(20).reliable(),
            [this](const mavros_msgs::msg::State::SharedPtr msg) {
                const bool offboard_now = msg->mode == "OFFBOARD";
                if (offboard_now && !offboard_)
                {
                    trajectory_start_ = now();
                    trajectory_started_ = true;
                    RCLCPP_INFO(get_logger(), "RC selected OFFBOARD; trajectory clock started");
                }
                if (!offboard_now)
                {
                    trajectory_started_ = false;
                }
                offboard_ = offboard_now;
            });
    }

    bool initialize()
    {
        trajectory_ = std::make_shared<planner>(shared_from_this());
        trajectory_->getparam();
        if (!trajectory_->getparam_success())
        {
            RCLCPP_ERROR(get_logger(), "Failed to load trajectory parameters");
            return false;
        }

        trajectory_->poly_coeff = trajectory_->getcoeff();
        timer_ = create_wall_timer(
            std::chrono::milliseconds(40),
            [this]() {
                if (!trajectory_started_)
                {
                    return;
                }
                const double elapsed = (now() - trajectory_start_).seconds();
                controller_->setReferenceTrajectory(makeReference(*trajectory_, elapsed));
            });
        return true;
    }

private:
    std::shared_ptr<NmpcNode> controller_;
    std::shared_ptr<planner> trajectory_;
    rclcpp::Subscription<mavros_msgs::msg::State>::SharedPtr state_sub_;
    rclcpp::TimerBase::SharedPtr timer_;
    rclcpp::Time trajectory_start_{0, 0, RCL_ROS_TIME};
    bool offboard_{false};
    bool trajectory_started_{false};
};

int main(int argc, char **argv)
{
    rclcpp::init(argc, argv);

    auto controller = std::make_shared<NmpcNode>();
    controller->initialize();
    auto reference = std::make_shared<RealReferenceNode>(controller);
    if (!reference->initialize())
    {
        rclcpp::shutdown();
        return 1;
    }

    rclcpp::executors::MultiThreadedExecutor executor;
    executor.add_node(controller);
    executor.add_node(reference);
    executor.spin();

    rclcpp::shutdown();
    return 0;
}
