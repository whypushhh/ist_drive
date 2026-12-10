// Exercise the production hardware boundary without touching real GPIO devices.
#include "ist_gpio/hardware.hpp"

#include <cerrno>
#include <cstdarg>
#include <cstdio>
#include <cstring>
#include <iostream>
#include <stdexcept>
#include <string>
#include <vector>
#include <linux/gpio.h>
#include <sys/file.h>

namespace {
constexpr int kLock = 100, kChip = 101, kRelays = 102;
std::vector<int> closed;
std::vector<std::uint64_t> writes;
gpio_v2_line_request requested{};
bool fail_lock = false, fail_request = false, fail_write = false, wrong_label = false;
unsigned opened = 0;

void require(bool condition, const char *message) {
  if (!condition) throw std::runtime_error(message);
}
void reset() {
  closed.clear(); writes.clear(); requested = {};
  fail_lock = fail_request = fail_write = wrong_label = false;
  opened = 0;
}
template<typename F> void throws(F operation) {
  bool caught = false;
  try { operation(); } catch (const std::exception &) { caught = true; }
  require(caught, "Expected operation to fail");
}
ist_gpio::HardwareConfig config() {
  ist_gpio::HardwareConfig result;
  result.gpio_chip = "/dev/gpiochip-test";
  return result;
}
}

extern "C" int __wrap_open(const char *path, int, ...) {
  ++opened;
  if (std::strcmp(path, "/run/lock/ist_gpio.lock") == 0) return kLock;
  if (std::strcmp(path, "/dev/gpiochip-test") == 0) return kChip;
  errno = ENOENT;
  return -1;
}
extern "C" int __wrap_close(int fd) { closed.push_back(fd); return 0; }
extern "C" int __wrap_flock(int fd, int operation) {
  require(fd == kLock && operation == (LOCK_EX | LOCK_NB), "Missing exclusive nonblocking lock");
  if (fail_lock) { errno = EWOULDBLOCK; return -1; }
  return 0;
}
extern "C" int __wrap_ioctl(int fd, unsigned long operation, ...) {
  va_list args;
  va_start(args, operation);
  void *data = va_arg(args, void *);
  va_end(args);
  if (operation == GPIO_GET_CHIPINFO_IOCTL) {
    require(fd == kChip, "Chip info on wrong fd");
    auto *info = static_cast<gpiochip_info *>(data);
    std::strcpy(info->label, wrong_label ? "other-controller" : "pinctrl-rp1");
  } else if (operation == GPIO_V2_GET_LINEINFO_IOCTL) {
    auto *info = static_cast<gpio_v2_line_info *>(data);
    require(info->offset == 16 || info->offset == 20, "Touched unused GPIO line");
    std::snprintf(info->name, sizeof(info->name), "GPIO%u", info->offset);
  } else if (operation == GPIO_V2_GET_LINE_IOCTL) {
    if (fail_request) { errno = EBUSY; return -1; }
    auto *request = static_cast<gpio_v2_line_request *>(data);
    requested = *request;
    request->fd = kRelays;
  } else if (operation == GPIO_V2_LINE_SET_VALUES_IOCTL) {
    require(fd == kRelays, "Relay write on wrong fd");
    const auto *values = static_cast<gpio_v2_line_values *>(data);
    require(values->mask == 3, "Relay write touched other lines");
    if (fail_write) { errno = EIO; return -1; }
    writes.push_back(values->bits);
  } else {
    throw std::runtime_error("Unexpected ioctl (non-relay hardware used)");
  }
  return 0;
}

int main() {
  try {
    reset();
    {
      ist_gpio::Hardware hardware(config());
      require(requested.num_lines == 2 && requested.offsets[0] == 16 && requested.offsets[1] == 20,
              "Wrong relay mapping");
      require(requested.config.flags == GPIO_V2_LINE_FLAG_OUTPUT && requested.config.num_attrs == 1 &&
              requested.config.attrs[0].attr.id == GPIO_V2_LINE_ATTR_ID_OUTPUT_VALUES &&
              requested.config.attrs[0].attr.values == 1 && requested.config.attrs[0].mask == 3,
              "Must start yellow ON / green OFF in the output request");
      hardware.setRelay(0, false);
      hardware.setRelay(1, true);
      hardware.setRelay(0, true);
      hardware.setRelay(0, true);
      require(writes == std::vector<std::uint64_t>({0, 2, 3}), "Independent/duplicate commands failed");
      hardware.setStatus(true);
      hardware.setStatus(false);
      hardware.setStatus(false);
      require(writes == std::vector<std::uint64_t>({0, 2, 3, 2, 1}), "Atomic status/duplicate writes failed");
      throws([&] { hardware.setRelay(2, true); });
    }
    require(writes.back() == 1, "Destructor did not restore yellow ON / green OFF");
    require(closed == std::vector<int>({kRelays, kChip, kLock}), "GPIO ownership cleanup order failed");

    reset();
    {
      auto cfg = config();
      cfg.relay_active_high = {{false, true}};
      ist_gpio::Hardware hardware(cfg);
      require(requested.config.attrs[0].attr.values == 0, "Active-low yellow must start ON");
      hardware.setRelay(0, false);
      hardware.setRelay(1, true);
      require(writes == std::vector<std::uint64_t>({1, 3}), "Mixed polarity commands failed");
      require(hardware.stop() && writes.back() == 0, "Mixed polarity yellow failed");
    }

    reset();
    {
      ist_gpio::Hardware hardware(config());
      fail_write = true;
      throws([&] { hardware.setRelay(1, true); });
      require(!hardware.stop(), "Write failure must be reported");
      fail_write = false;
      require(hardware.stop() && writes.back() == 1, "Yellow was not retried after failure");
    }
    reset();
    auto invalid = config();
    invalid.relays = {{16, 21}};
    throws([&] { ist_gpio::Hardware hardware(invalid); });
    invalid.relays = {{16, 16}};
    throws([&] { ist_gpio::Hardware hardware(invalid); });
    require(opened == 0, "Invalid config must not open hardware");

    reset(); fail_lock = true;
    throws([] { ist_gpio::Hardware hardware(config()); });
    require(opened == 1 && closed == std::vector<int>({kLock}), "Lock conflict must stop before chip open");
    reset(); fail_request = true;
    throws([] { ist_gpio::Hardware hardware(config()); });
    require(writes.empty() && closed == std::vector<int>({kChip, kLock}), "Busy lines must not be driven");
    reset(); wrong_label = true;
    throws([] { ist_gpio::Hardware hardware(config()); });
    require(writes.empty() && closed == std::vector<int>({kChip, kLock}), "Wrong chip must be rejected");
    std::cout << "GPIO hardware tests passed\n";
  } catch (const std::exception &error) {
    std::cerr << error.what() << '\n';
    return 1;
  }
  return 0;
}
