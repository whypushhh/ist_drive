#include <array>
#include <memory>
#include <stdexcept>
#include <string>

#include <rclcpp/rclcpp.hpp>
#include <rcl_interfaces/msg/parameter_descriptor.hpp>
#include <std_msgs/msg/bool.hpp>

#include "ist_gpio/hardware.hpp"

namespace ist_gpio {
class GpioNode : public rclcpp::Node {
 public:
  GpioNode() : Node("ist_gpio_node", "/ist_robotics") {
    rcl_interfaces::msg::ParameterDescriptor descriptor;
    descriptor.read_only = true;
    HardwareConfig config;
    config.gpio_chip = declare_parameter<std::string>("gpio_chip", "", descriptor);
    for (std::size_t i = 0; i < subscriptions_.size(); ++i) {
      const auto name = "led_" + std::to_string(i + 1);
      const int pin = declare_parameter<int>(name + "_gpio", config.relays[i], descriptor);
      if (pin != 16 && pin != 20) throw std::invalid_argument(name + "_gpio must be 16 or 20");
      config.relays[i] = static_cast<unsigned>(pin);
      config.relay_active_high[i] = declare_parameter<bool>(name + "_active_high", true, descriptor);
    }
    hardware_ = std::make_unique<Hardware>(config);
    // Hold the last received command; do not replay old commands after a restart.
    const auto qos = rclcpp::QoS(1).reliable().durability_volatile();
    for (std::size_t i = 0; i < subscriptions_.size(); ++i) {
      const auto topic = "gpio/led_" + std::to_string(i + 1);
      subscriptions_[i] = create_subscription<std_msgs::msg::Bool>(topic, qos,
          [this, i](std_msgs::msg::Bool::ConstSharedPtr message) {
            hardware_->setRelay(i, message->data);
            if (state_[i] != message->data) {
              state_[i] = message->data;
              RCLCPP_INFO(get_logger(), "led_%zu: %s", i + 1, message->data ? "ON" : "OFF");
            }
          });
      RCLCPP_INFO(get_logger(), "%s -> GPIO%u (%s), initially OFF",
                  subscriptions_[i]->get_topic_name(), config.relays[i],
                  config.relay_active_high[i] ? "active-high" : "active-low");
    }
  }

  bool stop() { return hardware_->stop(); }

 private:
  std::unique_ptr<Hardware> hardware_;
  std::array<bool, 2> state_{{false, false}};
  std::array<rclcpp::Subscription<std_msgs::msg::Bool>::SharedPtr, 2> subscriptions_;
};
}  // namespace ist_gpio

int main(int argc, char **argv) {
  rclcpp::init(argc, argv);
  int result = 0;
  try {
    auto node = std::make_shared<ist_gpio::GpioNode>();
    rclcpp::spin(node);  // Serial callbacks preserve the other relay's state.
    if (!node->stop()) {
      RCLCPP_ERROR(node->get_logger(), "Failed to turn relays OFF during shutdown");
      result = 1;
    }
  } catch (const std::exception &error) {
    // Stack unwinding also attempts both OFF before releasing the GPIO request.
    RCLCPP_FATAL(rclcpp::get_logger("ist_gpio"), "%s", error.what());
    result = 1;
  }
  rclcpp::shutdown();
  return result;
}
