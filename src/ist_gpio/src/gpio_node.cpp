#include <array>
#include <memory>
#include <optional>
#include <stdexcept>
#include <string>
#include <vector>

#include <rclcpp/rclcpp.hpp>
#include <rcl_interfaces/msg/parameter_descriptor.hpp>
#include <std_msgs/msg/bool.hpp>

#include "ist_gpio/hardware.hpp"
#include "ist_gpio/status_monitor.hpp"

namespace ist_gpio {
class GpioNode : public rclcpp::Node {
 public:
  GpioNode() : Node("ist_gpio_node", "/ist_robotics") {
    rcl_interfaces::msg::ParameterDescriptor descriptor;
    descriptor.read_only = true;
    HardwareConfig config;
    automatic_status_ = declare_parameter<bool>("automatic_status", false, descriptor);
    const bool monitor_motor = declare_parameter<bool>("monitor_motor", true, descriptor);
    const int timeout_ms = declare_parameter<int>("health_timeout_ms", 2000, descriptor);
    const int settle_ms = declare_parameter<int>("ready_settle_ms", 500, descriptor);
    if (timeout_ms < 500 || settle_ms < 0)
      throw std::invalid_argument("health_timeout_ms must be >= 500 and ready_settle_ms >= 0");
    config.gpio_chip = declare_parameter<std::string>("gpio_chip", "", descriptor);
    for (std::size_t i = 0; i < subscriptions_.size(); ++i) {
      const std::string name = names_[i];
      const int pin = declare_parameter<int>(name + "_gpio", config.relays[i], descriptor);
      config.relays[i] = static_cast<unsigned>(pin);
      config.relay_active_high[i] = declare_parameter<bool>(
          name + "_active_high", config.relay_active_high[i], descriptor);
    }
    hardware_ = std::make_unique<Hardware>(config);
    // Hold the last received command; do not replay old commands after a restart.
    const auto qos = rclcpp::QoS(1).reliable().durability_volatile();
    for (std::size_t i = 0; i < subscriptions_.size(); ++i) {
      const auto topic = std::string("gpio/") + names_[i];
      subscriptions_[i] = create_subscription<std_msgs::msg::Bool>(topic, qos,
          [this, i](std_msgs::msg::Bool::ConstSharedPtr message, const rclcpp::MessageInfo &info) {
            if (automatic_status_ && i == kMotorBrake) {
              // Never treat our own automatic command as a fresh operator release.
              if (*brake_pub_ == info.get_rmw_message_info().publisher_gid) return;
              updateStatus(message->data);
              return;
            }
            if (automatic_status_) {
              RCLCPP_WARN_THROTTLE(get_logger(), *get_clock(), 5000,
                  "Manual LED command ignored in automatic_status mode; use standalone GPIO launch for testing");
              return;
            }
            if (i == kMotorBrake && !message->data && hardware_->motorFaultLatched()) {
              RCLCPP_WARN(get_logger(), "Motor fault: J26 release blocked until host reboot");
              return;
            }
            if (hardware_->setRelay(i, message->data)) {
              RCLCPP_INFO(get_logger(), "%s: %s", names_[i], message->data ? "ON" : "OFF");
            }
          });
      RCLCPP_INFO(get_logger(), "%s -> GPIO%u (%s), initially %s",
                  subscriptions_[i]->get_topic_name(), config.relays[i],
                  config.relay_active_high[i] ? "active-high" : "active-low", kInitialState[i] ? "ON" : "OFF");
    }
    if (automatic_status_) {
      brake_pub_ = create_publisher<std_msgs::msg::Bool>("gpio/motor_brake", qos);
      motor_hold_ = monitor_motor;
      brake_ = BrakeInterlock(monitor_motor);
      if (monitor_motor) {
        permit_pub_ = create_publisher<std_msgs::msg::Bool>("gpio/drive_allowed", qos);
        motor_brake_sub_ = create_subscription<std_msgs::msg::Bool>(
            "motor/brake", rclcpp::QoS(1).reliable().transient_local(),
            [this](std_msgs::msg::Bool::ConstSharedPtr msg) {
              motor_hold_ = msg->data;
              updateStatus();
            });
      }
      std::vector<std::string> components{"radiolink", "controller"};
      if (monitor_motor) components.emplace_back("motor");
      monitor_ = std::make_unique<StatusMonitor>(components,
          std::chrono::milliseconds(timeout_ms), std::chrono::milliseconds(settle_ms));
      for (const auto &component : components) {
        health_subscriptions_.push_back(create_subscription<std_msgs::msg::Bool>(
            "health/" + component, qos, [this, component](std_msgs::msg::Bool::ConstSharedPtr msg) {
              monitor_->update(component, msg->data, StatusMonitor::Clock::now());
              updateStatus();
            }));
      }
      status_timer_ = create_wall_timer(std::chrono::milliseconds(100), [this] {
        updateStatus();
        publishPermit();
      });
      updateStatus();
    } else {
      // A motor running separately can fault after a manual GPIO release.
      status_timer_ = create_wall_timer(std::chrono::milliseconds(100), [this] {
        if (hardware_->motorFaultLatched() && hardware_->setRelay(kMotorBrake, true))
          RCLCPP_ERROR(get_logger(), "Motor fault: J26 engaged until host reboot");
      });
    }
  }

  bool stop() { return hardware_->stop(); }

 private:
  void publishPermit() {
    if (!permit_pub_) return;
    std_msgs::msg::Bool msg;
    msg.data = !brake_.engaged();
    permit_pub_->publish(msg);
  }

  void updateStatus(std::optional<bool> command = std::nullopt) {
    const auto now = StatusMonitor::Clock::now();
    // The motor writes the latch before reporting the fault over ROS. Check
    // on every status tick and release request, including after a relaunch.
    const bool motor_fault = hardware_->motorFaultLatched();
    const bool ready = !motor_fault && monitor_->ready(now);
    const bool was_blocked = brake_.blocked();
    brake_.update(ready, motor_hold_);
    if (command && !brake_.command(*command)) {
      RCLCPP_WARN_THROTTLE(get_logger(), *get_clock(), 2000,
                          "Brake release rejected: waiting for healthy nodes and motor release");
    }
    // Apply locally even if DDS is disconnected. A status recovery never replays a release.
    const bool changed = hardware_->setStatus(ready, brake_.engaged());
    if (changed || (!was_blocked && brake_.blocked()) || last_status_.empty()) {
      publishPermit();
      if (!command || brake_.blocked()) {
        std_msgs::msg::Bool msg;
        msg.data = brake_.engaged();
        brake_pub_->publish(msg);
      }
      RCLCPP_INFO(get_logger(), "J26 brake: %s", brake_.engaged() ? "ENGAGED" : "RELEASED");
    }
    const auto reason = motor_fault ? "motor fault: inspect and reboot host" :
                        ready ? std::string("ready") : monitor_->pending(now);
    const auto description = reason.empty() ? std::string("waiting for stable health") : reason;
    if (description != last_status_) {
      RCLCPP_INFO(get_logger(), "Status LEDs: yellow=%s green=%s (%s), brake=%s",
                  ready ? "OFF" : "ON", ready ? "ON" : "OFF", description.c_str(),
                  brake_.engaged() ? "ENGAGED" : "RELEASED");
      last_status_ = description;
    }
  }
  const std::array<const char *, kRelayCount> names_{{"led_yellow", "led_green", "motor_brake"}};
  bool automatic_status_{false};
  BrakeInterlock brake_{false};
  bool motor_hold_{false};
  rclcpp::Publisher<std_msgs::msg::Bool>::SharedPtr brake_pub_, permit_pub_;
  rclcpp::Subscription<std_msgs::msg::Bool>::SharedPtr motor_brake_sub_;
  std::string last_status_;
  std::unique_ptr<Hardware> hardware_;
  std::unique_ptr<StatusMonitor> monitor_;
  std::array<rclcpp::Subscription<std_msgs::msg::Bool>::SharedPtr, kRelayCount> subscriptions_;
  std::vector<rclcpp::Subscription<std_msgs::msg::Bool>::SharedPtr> health_subscriptions_;
  rclcpp::TimerBase::SharedPtr status_timer_;
};
}  // namespace ist_gpio

int main(int argc, char **argv) {
  rclcpp::init(argc, argv);
  int result = 0;
  try {
    auto node = std::make_shared<ist_gpio::GpioNode>();
    rclcpp::spin(node);
    if (!node->stop()) {
      RCLCPP_ERROR(node->get_logger(), "Failed to set yellow ON / green OFF / motor_brake ON during shutdown");
      result = 1;
    }
  } catch (const std::exception &error) {
    // Stack unwinding attempts to restore all outputs before releasing GPIO ownership.
    RCLCPP_FATAL(rclcpp::get_logger("ist_gpio"), "%s", error.what());
    result = 1;
  }
  rclcpp::shutdown();
  return result;
}
