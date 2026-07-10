#include <chrono>
#include <cmath>
#include <iomanip>
#include <memory>
#include <sstream>
#include <string>

#include <geometry_msgs/msg/pose_stamped.hpp>
#include <mavros_msgs/msg/state.hpp>
#include <nav_msgs/msg/odometry.hpp>
#include <ncurses.h>
#include <rclcpp/rclcpp.hpp>

using namespace std::chrono_literals;

namespace
{
std::string format_double(double value)
{
    std::ostringstream oss;
    if (std::isfinite(value))
    {
        oss << std::fixed << std::setprecision(3) << value;
    }
    else
    {
        oss << "nan";
    }
    return oss.str();
}

std::string age_string(const rclcpp::Node &node, const rclcpp::Time &stamp)
{
    if (stamp.nanoseconds() == 0)
    {
        return "n/a";
    }

    std::ostringstream oss;
    oss << std::fixed << std::setprecision(2) << (node.now() - stamp).seconds() << " s";
    return oss.str();
}
}  // namespace

class FlightTuiNode : public rclcpp::Node
{
public:
    FlightTuiNode() : Node("flight_tui")
    {
        auto mavros_qos = rclcpp::QoS(rclcpp::KeepLast(20)).best_effort();
        auto state_qos = rclcpp::QoS(rclcpp::KeepLast(20)).reliable();

        state_sub_ = create_subscription<mavros_msgs::msg::State>(
            declare_parameter<std::string>("state_topic", "/mavros/state"),
            state_qos,
            std::bind(&FlightTuiNode::state_cb, this, std::placeholders::_1));

        local_odom_sub_ = create_subscription<nav_msgs::msg::Odometry>(
            declare_parameter<std::string>("local_odom_topic", "/mavros/local_position/odom"),
            mavros_qos,
            std::bind(&FlightTuiNode::local_odom_cb, this, std::placeholders::_1));

        vision_pose_sub_ = create_subscription<geometry_msgs::msg::PoseStamped>(
            declare_parameter<std::string>("vision_pose_topic", "/mavros/vision_pose/pose"),
            mavros_qos,
            std::bind(&FlightTuiNode::vision_pose_cb, this, std::placeholders::_1));

        initscr();
        cbreak();
        noecho();
        keypad(stdscr, TRUE);
        nodelay(stdscr, TRUE);
        curs_set(0);

        timer_ = create_wall_timer(200ms, std::bind(&FlightTuiNode::render, this));
    }

    ~FlightTuiNode() override
    {
        endwin();
    }

private:
    static constexpr int kLabelCol = 2;
    static constexpr int kValueCol = 22;

    void state_cb(const mavros_msgs::msg::State::SharedPtr msg)
    {
        last_state_ = *msg;
        has_state_ = true;
        last_state_rx_time_ = now();
    }

    void local_odom_cb(const nav_msgs::msg::Odometry::SharedPtr msg)
    {
        last_local_odom_ = *msg;
        has_local_odom_ = true;
        last_local_odom_rx_time_ = now();
    }

    void vision_pose_cb(const geometry_msgs::msg::PoseStamped::SharedPtr msg)
    {
        last_vision_pose_ = *msg;
        has_vision_pose_ = true;
        last_vision_pose_rx_time_ = now();
    }

    void write_line(int row, const std::string &label, const std::string &value)
    {
        move(row, 0);
        clrtoeol();
        mvprintw(row, kLabelCol, "%-18s %s", (label + ":").c_str(), value.c_str());
    }

    void write_section(int row, const std::string &title)
    {
        move(row, 0);
        clrtoeol();
        mvprintw(row, 0, "%s", title.c_str());
        move(row + 1, 0);
        clrtoeol();
        for (int i = 0; i < std::min(COLS, static_cast<int>(title.size())); ++i)
        {
            mvaddch(row + 1, i, '-');
        }
    }

    std::string bool_text(bool value) const
    {
        return value ? "true" : "false";
    }

    std::string value_or_no_data(bool has_value, const std::string &value) const
    {
        return has_value ? value : "no data";
    }

    void render()
    {
        int ch = getch();
        if (ch == 'q' || ch == 'Q')
        {
            rclcpp::shutdown();
            return;
        }

        erase();
        mvprintw(0, 0, "MAVROS Flight TUI");
        mvprintw(1, 0, "================");

        write_section(3, "STATE");
        write_line(5, "connected", value_or_no_data(has_state_, bool_text(last_state_.connected)));
        write_line(6, "armed", value_or_no_data(has_state_, bool_text(last_state_.armed)));
        write_line(7, "guided", value_or_no_data(has_state_, bool_text(last_state_.guided)));
        write_line(8, "mode", value_or_no_data(has_state_, last_state_.mode.empty() ? "(empty)" : last_state_.mode));
        write_line(9, "state age", has_state_ ? age_string(*this, last_state_rx_time_) : "n/a");

        write_section(11, "LOCAL POSITION ODOM");
        write_line(13, "x", has_local_odom_ ? format_double(last_local_odom_.pose.pose.position.x) : "no data");
        write_line(14, "y", has_local_odom_ ? format_double(last_local_odom_.pose.pose.position.y) : "no data");
        write_line(15, "z", has_local_odom_ ? format_double(last_local_odom_.pose.pose.position.z) : "no data");
        write_line(16, "vx", has_local_odom_ ? format_double(last_local_odom_.twist.twist.linear.x) : "no data");
        write_line(17, "vy", has_local_odom_ ? format_double(last_local_odom_.twist.twist.linear.y) : "no data");
        write_line(18, "vz", has_local_odom_ ? format_double(last_local_odom_.twist.twist.linear.z) : "no data");
        write_line(19, "qx", has_local_odom_ ? format_double(last_local_odom_.pose.pose.orientation.x) : "no data");
        write_line(20, "qy", has_local_odom_ ? format_double(last_local_odom_.pose.pose.orientation.y) : "no data");
        write_line(21, "qz", has_local_odom_ ? format_double(last_local_odom_.pose.pose.orientation.z) : "no data");
        write_line(22, "qw", has_local_odom_ ? format_double(last_local_odom_.pose.pose.orientation.w) : "no data");
        write_line(23, "odom age", has_local_odom_ ? age_string(*this, last_local_odom_rx_time_) : "n/a");

        write_section(25, "VISION INPUT");
        write_line(27, "x", has_vision_pose_ ? format_double(last_vision_pose_.pose.position.x) : "no data");
        write_line(28, "y", has_vision_pose_ ? format_double(last_vision_pose_.pose.position.y) : "no data");
        write_line(29, "z", has_vision_pose_ ? format_double(last_vision_pose_.pose.position.z) : "no data");
        write_line(30, "qx", has_vision_pose_ ? format_double(last_vision_pose_.pose.orientation.x) : "no data");
        write_line(31, "qy", has_vision_pose_ ? format_double(last_vision_pose_.pose.orientation.y) : "no data");
        write_line(32, "qz", has_vision_pose_ ? format_double(last_vision_pose_.pose.orientation.z) : "no data");
        write_line(33, "qw", has_vision_pose_ ? format_double(last_vision_pose_.pose.orientation.w) : "no data");
        write_line(34, "vision age", has_vision_pose_ ? age_string(*this, last_vision_pose_rx_time_) : "n/a");

        move(36, 0);
        clrtoeol();
        mvprintw(36, 0, "Ctrl-C or q to exit");
        refresh();
    }

    rclcpp::Subscription<mavros_msgs::msg::State>::SharedPtr state_sub_;
    rclcpp::Subscription<nav_msgs::msg::Odometry>::SharedPtr local_odom_sub_;
    rclcpp::Subscription<geometry_msgs::msg::PoseStamped>::SharedPtr vision_pose_sub_;
    rclcpp::TimerBase::SharedPtr timer_;

    mavros_msgs::msg::State last_state_{};
    nav_msgs::msg::Odometry last_local_odom_{};
    geometry_msgs::msg::PoseStamped last_vision_pose_{};

    bool has_state_{false};
    bool has_local_odom_{false};
    bool has_vision_pose_{false};

    rclcpp::Time last_state_rx_time_{0, 0, RCL_ROS_TIME};
    rclcpp::Time last_local_odom_rx_time_{0, 0, RCL_ROS_TIME};
    rclcpp::Time last_vision_pose_rx_time_{0, 0, RCL_ROS_TIME};
};

int main(int argc, char **argv)
{
    rclcpp::init(argc, argv);
    rclcpp::spin(std::make_shared<FlightTuiNode>());
    rclcpp::shutdown();
    return 0;
}
