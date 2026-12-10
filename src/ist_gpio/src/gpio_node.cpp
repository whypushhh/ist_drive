#include <array>
#include <memory>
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
      if (pin != 16 && pin != 20) throw std::invalid_argument(name + "_gpio must be 16 or 20");
      config.relays[i] = static_cast<unsigned>(pin);
      config.relay_active_high[i] = declare_parameter<bool>(name + "_active_high", true, descriptor);
    }
    hardware_ = std::make_unique<Hardware>(config);
    // Hold the last received command; do not replay old commands after a restart.
    const auto qos = rclcpp::QoS(1).reliable().durability_volatile();
    for (std::size_t i = 0; i < subscriptions_.size(); ++i) {
      const auto topic = std::string("gpio/") + names_[i];
      subscriptions_[i] = create_subscription<std_msgs::msg::Bool>(topic, qos,
          [this, i](std_msgs::msg::Bool::ConstSharedPtr message) {
            if (automatic_status_) {
              RCLCPP_WARN_THROTTLE(get_logger(), *get_clock(), 5000,
                  "Manual LED command ignored in automatic_status mode; use standalone GPIO launch for testing");
              return;
            }
            hardware_->setRelay(i, message->data);
            if (state_[i] != message->data) {
              state_[i] = message->data;
              RCLCPP_INFO(get_logger(), "%s: %s", names_[i], message->data ? "ON" : "OFF");
            }
          });
      RCLCPP_INFO(get_logger(), "%s -> GPIO%u (%s), initially %s",
                  subscriptions_[i]->get_topic_name(), config.relays[i],
                  config.relay_active_high[i] ? "active-high" : "active-low", i == 0 ? "ON" : "OFF");
    }
    if (automatic_status_) {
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
      status_timer_ = create_wall_timer(std::chrono::milliseconds(100), [this] { updateStatus(); });
      updateStatus();
    }
  }

  bool stop() { return hardware_->stop(); }

 private:
  void updateStatus() {
    const auto now = StatusMonitor::Clock::now();
    const bool ready = monitor_->ready(now);
    hardware_->setStatus(ready);
    state_ = {{!ready, ready}};
    const auto reason = ready ? std::string("ready") : monitor_->pending(now);
    const auto description = reason.empty() ? std::string("waiting for stable health") : reason;
    if (description != last_status_) {
      RCLCPP_INFO(get_logger(), "Status LEDs: yellow=%s green=%s (%s)",
                  ready ? "OFF" : "ON", ready ? "ON" : "OFF", description.c_str());
      last_status_ = description;
    }
  }
  const std::array<const char *, 2> names_{{"led_yellow", "led_green"}};
  bool automatic_status_{false};
  std::string last_status_;
  std::unique_ptr<Hardware> hardware_;
  std::unique_ptr<StatusMonitor> monitor_;
  std::array<bool, 2> state_{{true, false}};
  std::array<rclcpp::Subscription<std_msgs::msg::Bool>::SharedPtr, 2> subscriptions_;
  std::vector<rclcpp::Subscription<std_msgs::msg::Bool>::SharedPtr> health_subscriptions_;
  rclcpp::TimerBase::SharedPtr status_timer_;
};
}  // namespace ist_gpio

int main(int argc, char **argv) {
  rclcpp::init(argc, argv);
  int result = 0;
  try {
    auto node = std::make_shared<ist_gpio::GpioNode>();
    rclcpp::spin(node);  // Serial callbacks preserve the other relay's state.
    if (!node->stop()) {
      RCLCPP_ERROR(node->get_logger(), "Failed to set yellow ON / green OFF during shutdown");
      result = 1;
    }
  } catch (const std::exception &error) {
    // Stack unwinding attempts yellow ON / green OFF before releasing GPIO ownership.
    RCLCPP_FATAL(rclcpp::get_logger("ist_gpio"), "%s", error.what());
    result = 1;
  }
  rclcpp::shutdown();
  return result;
}
