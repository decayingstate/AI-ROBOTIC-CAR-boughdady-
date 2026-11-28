#include <rclcpp/rclcpp.hpp>
#include <rclcpp_action/rclcpp_action.hpp>
#include <geometry_msgs/msg/twist.hpp>
#include <sensor_msgs/msg/laser_scan.hpp>
#include <std_msgs/msg/string.hpp>
#include <nav2_msgs/action/navigate_to_pose.hpp>
#include <algorithm>
#include <string>
#include <unordered_map>

using NavigateToPose = nav2_msgs::action::NavigateToPose;

struct Waypoint {
    double x;
    double y;
    double qw;
};

class SafetyCommanderNode : public rclcpp::Node {
public:
    SafetyCommanderNode() : Node("safety_commander_node") {
        cmd_pub_ = this->create_publisher<geometry_msgs::msg::Twist>("/cmd_vel", 10);
        scan_sub_ = this->create_subscription<sensor_msgs::msg::LaserScan>(
            "/scan", rclcpp::SensorDataQoS(),
            std::bind(&SafetyCommanderNode::scan_callback, this, std::placeholders::_1));
        voice_sub_ = this->create_subscription<std_msgs::msg::String>(
            "/voice_command", 10,
            std::bind(&SafetyCommanderNode::voice_callback, this, std::placeholders::_1));

        nav_client_ = rclcpp_action::create_client<NavigateToPose>(this, "navigate_to_pose");

        locations_["office 101"] = {2.45, -1.10, 1.0};
        locations_["office 103"] = {8.90,  3.20, 0.707};

        timer_ = this->create_wall_timer(
            std::chrono::milliseconds(50),
            std::bind(&SafetyCommanderNode::control_loop, this));

        RCLCPP_INFO(this->get_logger(), "C++ Safety Commander initialized (20 Hz)");
    }

private:
    void scan_callback(const sensor_msgs::msg::LaserScan::SharedPtr msg) {
        float front_min = 99.0f;
        float rear_min  = 99.0f;
        const size_t n = msg->ranges.size();

        for (size_t i = 0; i < n; ++i) {
            float r = msg->ranges[i];
            if (r < 0.05f || r > 10.0f || std::isnan(r)) continue;
            float angle_deg = (msg->angle_min + i * msg->angle_increment) * 180.0f / 3.14159265f;
            if (angle_deg < 0.0f) angle_deg += 360.0f;

            if (angle_deg <= 30.0f || angle_deg >= 330.0f) {
                front_min = std::min(front_min, r);
            } else if (angle_deg >= 150.0f && angle_deg <= 210.0f) {
                rear_min = std::min(rear_min, r);
            }
        }
        min_front_dist_ = front_min;
        min_rear_dist_  = rear_min;
    }

    void voice_callback(const std_msgs::msg::String::SharedPtr msg) {
        const std::string &cmd = msg->data;
        if (cmd.find("stop") != std::string::npos) {
            cancel_nav();
            manual_active_ = false;
            manual_twist_ = geometry_msgs::msg::Twist();
            cmd_pub_->publish(manual_twist_);
        } else if (cmd.find("go forward") != std::string::npos) {
            cancel_nav();
            manual_active_ = true;
            manual_twist_.linear.x = 0.25;
            manual_twist_.angular.z = 0.0;
        } else if (cmd.find("go back") != std::string::npos) {
            cancel_nav();
            manual_active_ = true;
            manual_twist_.linear.x = -0.20;
            manual_twist_.angular.z = 0.0;
        } else if (cmd.find("turn left") != std::string::npos) {
            cancel_nav();
            manual_active_ = true;
            manual_twist_.linear.x = 0.0;
            manual_twist_.angular.z = 0.6;
        } else if (cmd.find("turn right") != std::string::npos) {
            cancel_nav();
            manual_active_ = true;
            manual_twist_.linear.x = 0.0;
            manual_twist_.angular.z = -0.6;
        } else if (cmd.find("office 101") != std::string::npos) {
            send_nav_goal("office 101");
        } else if (cmd.find("office 103") != std::string::npos) {
            send_nav_goal("office 103");
        }
    }

    void control_loop() {
        if (!manual_active_) return;

        geometry_msgs::msg::Twist safe_cmd;
        if (manual_twist_.linear.x > 0.0 && min_front_dist_ < 0.45f) {
            manual_active_ = false;
            RCLCPP_WARN_THROTTLE(this->get_logger(), *this->get_clock(), 1000, "Front obstacle! Emergency stop.");
        } else if (manual_twist_.linear.x < 0.0 && min_rear_dist_ < 0.45f) {
            manual_active_ = false;
            RCLCPP_WARN_THROTTLE(this->get_logger(), *this->get_clock(), 1000, "Rear obstacle! Emergency stop.");
        } else {
            safe_cmd = manual_twist_;
        }
        cmd_pub_->publish(safe_cmd);
    }

    void send_nav_goal(const std::string &name) {
        manual_active_ = false;
        if (!nav_client_->wait_for_action_server(std::chrono::seconds(1))) {
            RCLCPP_ERROR(this->get_logger(), "Nav2 action server unavailable");
            return;
        }
        auto goal_msg = NavigateToPose::Goal();
        goal_msg.pose.header.frame_id = "map";
        goal_msg.pose.header.stamp = this->now();
        goal_msg.pose.pose.position.x = locations_[name].x;
        goal_msg.pose.pose.position.y = locations_[name].y;
        goal_msg.pose.pose.orientation.w = locations_[name].qw;
        nav_client_->async_send_goal(goal_msg);
        RCLCPP_INFO(this->get_logger(), "Navigating to %s", name.c_str());
    }

    void cancel_nav() {
        nav_client_->async_cancel_all_goals();
    }

    rclcpp::Publisher<geometry_msgs::msg::Twist>::SharedPtr cmd_pub_;
    rclcpp::Subscription<sensor_msgs::msg::LaserScan>::SharedPtr scan_sub_;
    rclcpp::Subscription<std_msgs::msg::String>::SharedPtr voice_sub_;
    rclcpp_action::Client<NavigateToPose>::SharedPtr nav_client_;
    rclcpp::TimerBase::SharedPtr timer_;

    std::unordered_map<std::string, Waypoint> locations_;
    geometry_msgs::msg::Twist manual_twist_;
    bool manual_active_ = false;
    float min_front_dist_ = 99.0f;
    float min_rear_dist_  = 99.0f;
};

int main(int argc, char **argv) {
    rclcpp::init(argc, argv);
    rclcpp::spin(std::make_shared<SafetyCommanderNode>());
    rclcpp::shutdown();
    return 0;
}
