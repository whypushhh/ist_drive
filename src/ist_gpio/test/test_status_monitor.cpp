#include "ist_gpio/status_monitor.hpp"
#include <iostream>
#include <stdexcept>

void require(bool value, const char *message) {
  if (!value) throw std::runtime_error(message);
}

int main() {
  using namespace std::chrono_literals;
  using Monitor = ist_gpio::StatusMonitor;
  const auto start = Monitor::Time{};
  try {
    Monitor monitor({"radiolink", "controller", "motor"}, 2000ms, 500ms);
    require(!monitor.ready(start), "Startup must not be ready");
    monitor.update("radiolink", true, start);
    monitor.update("controller", true, start);
    require(!monitor.ready(start + 500ms), "Missing motor must block green");
    monitor.update("motor", true, start + 500ms);
    require(!monitor.ready(start + 500ms), "Ready requires settling");
    require(!monitor.ready(start + 999ms), "Settling ended too early");
    require(monitor.ready(start + 1000ms), "All healthy must become ready");
    monitor.update("motor", false, start + 1100ms);
    require(!monitor.ready(start + 1100ms), "Motor error must immediately turn green off");
    monitor.update("motor", true, start + 1200ms);
    require(!monitor.ready(start + 1200ms), "Recovery requires new settling");
    require(monitor.ready(start + 1700ms), "Recovery should settle");
    require(!monitor.ready(start + 2000ms), "Stale receiver/controller must block green");

    Monitor no_motor({"radiolink", "controller"}, 2000ms, 500ms);
    no_motor.update("radiolink", true, start);
    no_motor.update("controller", true, start);
    require(!no_motor.ready(start), "Disabled motor still requires settling");
    require(no_motor.ready(start + 500ms), "Disabled motor must not be awaited");
    // Simulate executor stall: new reports arrive before the timer notices expiry.
    no_motor.update("radiolink", true, start + 3000ms);
    no_motor.update("controller", true, start + 3000ms);
    require(!no_motor.ready(start + 3000ms), "Late reports must not bypass settling");
    require(no_motor.ready(start + 3500ms), "Fresh recovered reports should settle");
    std::cout << "Status monitor tests passed\n";
  } catch (const std::exception &error) {
    std::cerr << error.what() << '\n';
    return 1;
  }
}
