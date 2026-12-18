#include "radiolink_joy/sbus.hpp"

#include <geometry_msgs/msg/twist.hpp>
#include <rclcpp/rclcpp.hpp>
#include <std_msgs/msg/bool.hpp>
#include <std_msgs/msg/empty.hpp>
#include <std_msgs/msg/string.hpp>
#include <std_msgs/msg/u_int16_multi_array.hpp>
#include <poll.h>
#include <unistd.h>
#include <cerrno>
#include <cstring>
#include <set>

namespace radiolink_joy {
int open_sbus_port(const std::string& path);

using namespace std::chrono_literals;
using Clock = std::chrono::steady_clock;

class Receiver : public rclcpp::Node {
public:
    Receiver() : Node("radiolink_joy")
    {
        port_ = declare_parameter<std::string>("port", "/dev/ttyUSB0");
        const int timeout_ms = declare_parameter<int>("signal_timeout_ms", 250);
        if (timeout_ms <= 0) throw std::invalid_argument("signal_timeout_ms must be positive");
        signal_timeout_ = std::chrono::milliseconds(timeout_ms);
        auto& m = mapping_;
        m.forward = declare_parameter<int>("forward_channel", m.forward);
        m.turn = declare_parameter<int>("turn_channel", m.turn);
        m.swb = declare_parameter<int>("swb_channel", m.swb);
        m.swa = declare_parameter<int>("swa_channel", m.swa);
        m.vrb = declare_parameter<int>("vrb_channel", m.vrb);
        const std::set<int> channels{m.forward, m.turn, m.swb, m.swa, m.vrb};
        if (channels.size() != 5 || *channels.begin() < 1 || *channels.rbegin() > 8)
            throw std::invalid_argument("Expected five distinct channel numbers in [1, 8]");
        m.low = declare_parameter<int>("raw_min", m.low);
        m.center = declare_parameter<int>("raw_center", m.center);
        m.high = declare_parameter<int>("raw_max", m.high);
        m.invert_forward = declare_parameter<bool>("invert_forward", m.invert_forward);
        m.invert_turn = declare_parameter<bool>("invert_turn", m.invert_turn);
        m.invert_vrb = declare_parameter<bool>("invert_vrb", m.invert_vrb);
        m.swb_up_is_low = declare_parameter<bool>("swb_up_is_low", m.swb_up_is_low);
        m.swa_up_is_low = declare_parameter<bool>("swa_up_is_low", m.swa_up_is_low);
        m.deadzone = declare_parameter<double>("deadzone", m.deadzone);
        m.endpoint_margin = declare_parameter<double>("endpoint_margin", m.endpoint_margin);
        m.min_linear = declare_parameter<double>("min_linear_mps", m.min_linear);
        m.max_linear = declare_parameter<double>("max_linear_mps", m.max_linear);
        m.min_angular = declare_parameter<double>("min_angular_radps", m.min_angular);
        m.max_angular = declare_parameter<double>("max_angular_radps", m.max_angular);
        const auto valid_limits = [](double low, double high) {
            return low >= 0 && low <= high && high > 0 && std::isfinite(high);
        };
        if (m.low < 0 || m.low >= m.center || m.center >= m.high || m.high > 2047 ||
            !(m.endpoint_margin >= 0 && m.endpoint_margin < 0.5) ||
            !(m.deadzone >= 0 && m.deadzone < 1 - m.endpoint_margin) ||
            !valid_limits(m.min_linear, m.max_linear) || !valid_limits(m.min_angular, m.max_angular))
            throw std::invalid_argument("Invalid SBUS calibration or speed limits");
        raw_ = create_publisher<std_msgs::msg::UInt16MultiArray>("joy/channels", 1);
        const auto state_qos = rclcpp::QoS(1).reliable().transient_local();
        mode_ = create_publisher<std_msgs::msg::String>("joy/requested_mode", state_qos);
        swa_ = create_publisher<std_msgs::msg::Bool>("joy/swa", state_qos);
        heartbeat_ = create_publisher<std_msgs::msg::Empty>("joy/heartbeat", 1);
        health_ = create_publisher<std_msgs::msg::Bool>("health/radiolink", rclcpp::QoS(1).reliable());
        cmd_ = create_publisher<geometry_msgs::msg::Twist>("joy/cmd_vel", 1);
        timer_ = create_wall_timer(5ms, [this] { tick(); });
        health_timer_ = create_wall_timer(200ms, [this] { report_health(true); });
    }

    ~Receiver() override { if (fd_ >= 0) close(fd_); }

private:
    void report_health(bool force = false)
    {
        // LED health describes the receiver node/serial device, not transmitter power.
        // Missing frames and failsafe clear manual input while preserving SWB.
        const bool healthy = fd_ >= 0;
        if (force || !last_health_ || *last_health_ != healthy) {
            std_msgs::msg::Bool message;
            message.data = healthy;
            health_->publish(message);
            last_health_ = healthy;
        }
    }

    void publish(const Controls& controls)
    {
        if (controls.mode && controls.mode != last_mode_) {
            std_msgs::msg::String mode;
            mode.data = *controls.mode;
            mode_->publish(mode);
            RCLCPP_INFO(get_logger(), "Requested mode: %s -> %s",
                        last_mode_ ? last_mode_->c_str() : "(initial)", mode.data.c_str());
            last_mode_ = mode.data;
        }
        if (!last_swa_ || *last_swa_ != controls.swa) {
            std_msgs::msg::Bool swa;
            swa.data = controls.swa;
            swa_->publish(swa);
            RCLCPP_INFO(get_logger(), "SWA: %s -> %s",
                        last_swa_ ? (*last_swa_ ? "true" : "false") : "(initial)",
                        swa.data ? "true" : "false");
            last_swa_ = swa.data;
        }
        geometry_msgs::msg::Twist cmd;
        cmd.linear.x = controls.linear;
        cmd.angular.z = controls.angular;
        cmd_->publish(cmd);
    }

    void disconnect()
    {
        close(fd_);
        fd_ = -1;
        decoder_ = Decoder{};
        last_frame_.reset();
        publish({"stop", 0, 0, false});
        report_health();
        RCLCPP_WARN(get_logger(), "SBUS disconnected: %s", port_.c_str());
    }

    void tick()
    {
        const auto now = Clock::now();
        if (last_frame_ && now - *last_frame_ >= signal_timeout_) {
            last_frame_.reset();
            decoder_ = Decoder{};
            publish(Controls{});  // Radio silence is not a switch movement.
        }
        if (fd_ < 0) {
            if (now < next_open_) return;
            next_open_ = now + 1s;
            fd_ = open_sbus_port(port_);
            if (fd_ < 0) {
                RCLCPP_WARN_THROTTLE(get_logger(), log_clock_, 5000, "SBUS %s: %s", port_.c_str(), strerror(errno));
                return;
            }
            next_signal_warning_ = now + 2s;
            report_health();
            RCLCPP_INFO(get_logger(), "SBUS open: %s (100000 8E2)", port_.c_str());
        }
        if (now >= next_signal_warning_) {
            RCLCPP_INFO(get_logger(), "Waiting for SBUS input on %s (transmitter may be off).",
                        port_.c_str());
            next_signal_warning_ = now + 5s;
        }
        pollfd pfd{fd_, POLLIN, 0};
        if (poll(&pfd, 1, 0) < 0) {
            if (errno != EINTR) disconnect();
            return;
        }
        if (pfd.revents & (POLLHUP | POLLERR | POLLNVAL)) { disconnect(); return; }
        if (!(pfd.revents & POLLIN)) return;
        uint8_t bytes[512];
        const auto n = read(fd_, bytes, sizeof(bytes));
        if (n < 0) {
            if (errno != EAGAIN && errno != EINTR) disconnect();
            return;
        }
        // A backed-up serial queue can contain commands from before a host stall.
        if (n == static_cast<ssize_t>(sizeof(bytes))) { disconnect(); return; }
        std::optional<Frame> latest;
        bool saw_link_loss = false;
        for (ssize_t i = 0; i < n; ++i) {
            if (auto frame = decoder_.push(bytes[i])) {
                saw_link_loss |= frame->signal_lost;
                latest = frame;
            }
        }
        if (!latest) return;
        last_frame_ = now;
        next_signal_warning_ = now + 5s;
        latest->signal_lost = saw_link_loss;
        std_msgs::msg::UInt16MultiArray raw;
        raw.data.assign(latest->channels.begin(), latest->channels.end());
        raw_->publish(raw);
        publish(map_controls(*latest, mapping_));
        if (!latest->signal_lost) heartbeat_->publish(std_msgs::msg::Empty{});
    }

    std::string port_;
    Mapping mapping_;
    Decoder decoder_;
    int fd_ = -1;
    Clock::time_point next_open_{}, next_signal_warning_{};
    std::chrono::milliseconds signal_timeout_{250};
    std::optional<Clock::time_point> last_frame_;
    std::optional<std::string> last_mode_;
    std::optional<bool> last_swa_;
    std::optional<bool> last_health_;
    rclcpp::Clock log_clock_{RCL_STEADY_TIME};
    rclcpp::Publisher<std_msgs::msg::UInt16MultiArray>::SharedPtr raw_;
    rclcpp::Publisher<std_msgs::msg::String>::SharedPtr mode_;
    rclcpp::Publisher<std_msgs::msg::Bool>::SharedPtr swa_;
    rclcpp::Publisher<std_msgs::msg::Empty>::SharedPtr heartbeat_;
    rclcpp::Publisher<std_msgs::msg::Bool>::SharedPtr health_;
    rclcpp::Publisher<geometry_msgs::msg::Twist>::SharedPtr cmd_;
    rclcpp::TimerBase::SharedPtr timer_;
    rclcpp::TimerBase::SharedPtr health_timer_;
};
} // namespace radiolink_joy

int main(int argc, char** argv)
{
    rclcpp::init(argc, argv);
    rclcpp::spin(std::make_shared<radiolink_joy::Receiver>());
    rclcpp::shutdown();
}
