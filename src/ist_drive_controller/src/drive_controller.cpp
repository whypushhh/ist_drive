#include "drive_selector.hpp"

#include <geometry_msgs/msg/twist.hpp>
#include <rclcpp/rclcpp.hpp>
#include <std_msgs/msg/empty.hpp>
#include <std_msgs/msg/bool.hpp>
#include <std_msgs/msg/string.hpp>

namespace ist_drive_controller {
using Twist = geometry_msgs::msg::Twist;
using String = std_msgs::msg::String;

class Controller : public rclcpp::Node {
public:
    Controller() : Node("drive_controller"),
        selector_(timeout("radio_timeout_ms", 250), timeout("command_timeout_ms", 300))
    {
        output_ = create_publisher<Twist>("cmd_vel", 1);
        mode_ = create_publisher<String>("mode", rclcpp::QoS(1).transient_local());
        health_ = create_publisher<std_msgs::msg::Bool>("health/controller", rclcpp::QoS(1).reliable());
        radio_ = create_subscription<String>("joy/requested_mode", rclcpp::QoS(1).reliable().transient_local(), [this](String::ConstSharedPtr msg) {
            if (selector_.request(parse_mode(msg->data), Clock::now())) publish_transition();
        });
        heartbeat_ = create_subscription<std_msgs::msg::Empty>("joy/heartbeat", 1,
            [this](std_msgs::msg::Empty::ConstSharedPtr) {
                if (selector_.heartbeat(Clock::now())) publish_transition();
            });
        joy_ = command_input("joy/cmd_vel", Mode::joy);
        nav_ = command_input("move_base/cmd_vel", Mode::navigation);
        publish_transition();
        timer_ = create_wall_timer(std::chrono::milliseconds(20), [this] {
            const auto now = Clock::now();
            // LED liveness is independent of radio/command availability.
            report_health(now);
            if (selector_.expire_radio(now)) {
                publish_transition();
                return;
            }
            const auto velocity = selector_.output(now);
            Twist msg;
            msg.linear.x = velocity.x;
            msg.angular.z = velocity.yaw;
            output_->publish(msg);
        });
    }

private:
    void report_health(Time now)
    {
        if (now - last_health_publish_ >= std::chrono::milliseconds(200)) {
            std_msgs::msg::Bool message;
            message.data = true;  // A running control loop is ready, including radio-off stop.
            health_->publish(message);
            last_health_publish_ = now;
        }
    }

    std::chrono::milliseconds timeout(const char* key, int default_ms)
    {
        const int ms = declare_parameter<int>(key, default_ms);
        if (ms <= 0) throw std::invalid_argument(std::string(key) + " must be positive");
        return std::chrono::milliseconds(ms);
    }

    rclcpp::Subscription<Twist>::SharedPtr command_input(const char* topic, Mode source)
    {
        return create_subscription<Twist>(topic, 1, [this, source](Twist::ConstSharedPtr msg) {
            selector_.command(source, msg->linear.x, msg->angular.z, Clock::now());
        });
    }

    void publish_transition()
    {
        output_->publish(Twist{});
        String msg;
        switch (selector_.mode()) {
            case Mode::joy: msg.data = "joy"; break;
            case Mode::navigation: msg.data = "navigation"; break;
            case Mode::stop: msg.data = "stop"; break;
        }
        mode_->publish(msg);
        RCLCPP_INFO(get_logger(), "Drive mode: %s", msg.data.c_str());
    }

    DriveSelector selector_;
    rclcpp::Publisher<Twist>::SharedPtr output_;
    rclcpp::Publisher<String>::SharedPtr mode_;
    rclcpp::Publisher<std_msgs::msg::Bool>::SharedPtr health_;
    Time last_health_publish_{};
    rclcpp::Subscription<Twist>::SharedPtr joy_, nav_;
    rclcpp::Subscription<String>::SharedPtr radio_;
    rclcpp::Subscription<std_msgs::msg::Empty>::SharedPtr heartbeat_;
    rclcpp::TimerBase::SharedPtr timer_;
};
} // namespace ist_drive_controller

int main(int argc, char** argv)
{
    rclcpp::init(argc, argv);
    rclcpp::spin(std::make_shared<ist_drive_controller::Controller>());
    rclcpp::shutdown();
}
