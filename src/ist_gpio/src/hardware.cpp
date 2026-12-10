#include "ist_gpio/hardware.hpp"

#include <cerrno>
#include <cstring>
#include <filesystem>
#include <stdexcept>
#include <vector>

#include <fcntl.h>
#include <linux/gpio.h>
#include <sys/file.h>
#include <sys/ioctl.h>
#include <unistd.h>

namespace ist_gpio {
namespace {
void check(bool ok, const std::string &operation) {
  if (!ok) throw std::runtime_error(operation + ": " + std::strerror(errno));
}

int openChip(const std::string &specified) {
  std::vector<std::filesystem::path> paths;
  if (!specified.empty()) paths.emplace_back(specified);
  else {
    for (const auto &entry : std::filesystem::directory_iterator("/dev")) {
      if (entry.path().filename().string().rfind("gpiochip", 0) == 0) paths.push_back(entry.path());
    }
  }
  for (const auto &path : paths) {
    const int fd = ::open(path.c_str(), O_RDONLY | O_CLOEXEC);
    if (fd < 0) continue;
    gpiochip_info info{};
    if (::ioctl(fd, GPIO_GET_CHIPINFO_IOCTL, &info) == 0 &&
        std::strcmp(info.label, "pinctrl-rp1") == 0) return fd;
    ::close(fd);
  }
  throw std::runtime_error("Cannot open pinctrl-rp1 GPIO chip; check Raspberry Pi 5 and gpio group permissions");
}
}  // namespace

FileDescriptor::~FileDescriptor() { if (value_ >= 0) ::close(value_); }
void FileDescriptor::reset(int value) {
  if (value_ >= 0) ::close(value_);
  value_ = value;
}

Hardware::Hardware(const HardwareConfig &config) : config_(config) {
  // This package owns only the original K1/K2 lines. Reject duplicate/other pins.
  if (!((config.relays[0] == 16 && config.relays[1] == 20) ||
        (config.relays[0] == 20 && config.relays[1] == 16))) {
    throw std::invalid_argument("led_yellow_gpio and led_green_gpio must be GPIO16 and GPIO20, without duplicates");
  }
  lock_.reset(::open("/run/lock/ist_gpio.lock", O_RDWR | O_CLOEXEC));
  check(lock_.get() >= 0, "Open ist_gpio.lock (run install_gpio_service.sh on the host first)");
  check(::flock(lock_.get(), LOCK_EX | LOCK_NB) == 0, "ist_gpio already running or being configured");
  chip_.reset(openChip(config.gpio_chip));

  gpio_v2_line_request request{};
  request.num_lines = config.relays.size();
  std::strncpy(request.consumer, "ist_gpio", sizeof(request.consumer) - 1);
  for (std::size_t i = 0; i < config.relays.size(); ++i) {
    gpio_v2_line_info info{};
    info.offset = config.relays[i];
    check(::ioctl(chip_.get(), GPIO_V2_GET_LINEINFO_IOCTL, &info) == 0, "Read GPIO line info");
    if (std::string(info.name) != "GPIO" + std::to_string(config.relays[i])) {
      throw std::runtime_error("Unexpected GPIO line mapping");
    }
    request.offsets[i] = config.relays[i];
  }
  request.config.flags = GPIO_V2_LINE_FLAG_OUTPUT;
  request.config.num_attrs = 1;
  request.config.attrs[0].attr.id = GPIO_V2_LINE_ATTR_ID_OUTPUT_VALUES;
  request.config.attrs[0].attr.values = relayBits(state_);
  request.config.attrs[0].mask = 3;
  // Preserve the firmware's boot indication while taking ownership of both lines.
  check(::ioctl(chip_.get(), GPIO_V2_GET_LINE_IOCTL, &request) == 0,
        "Request GPIO16/20 (check pin conflicts and GPIO v2 kernel support)");
  relays_.reset(request.fd);
}

Hardware::~Hardware() { stop(); }

std::uint64_t Hardware::relayBits(const std::array<bool, 2> &state) const {
  std::uint64_t bits = 0;
  for (std::size_t i = 0; i < state.size(); ++i) {
    if (state[i] == config_.relay_active_high[i]) bits |= 1ULL << i;
  }
  return bits;
}

void Hardware::writeRelays(const std::array<bool, 2> &state) {
  gpio_v2_line_values values{};
  values.mask = 3;
  values.bits = relayBits(state);
  check(::ioctl(relays_.get(), GPIO_V2_LINE_SET_VALUES_IOCTL, &values) == 0, "Write relay GPIOs");
  state_ = state;
}

void Hardware::setRelay(std::size_t index, bool enabled) {
  if (index >= state_.size()) throw std::out_of_range("Invalid relay index");
  if (state_[index] == enabled) return;
  auto next = state_;
  next[index] = enabled;
  writeRelays(next);
}

void Hardware::setStatus(bool ready) {
  const std::array<bool, 2> next{{!ready, ready}};
  if (next != state_) writeRelays(next);  // Both colours change in one GPIO request.
}

bool Hardware::stop() noexcept {
  if (relays_.get() < 0) return true;
  // Always attempt yellow ON / green OFF, including after an uncertain write.
  try { writeRelays({{true, false}}); return true; }
  catch (...) { return false; }
}
}  // namespace ist_gpio
