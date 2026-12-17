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
constexpr std::uint64_t kAllRelays = (1ULL << kRelayCount) - 1;
constexpr std::uint64_t kLedMask = (1ULL << kYellow) | (1ULL << kGreen);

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
  if (!((config.relays[kYellow] == 16 && config.relays[kGreen] == 20) ||
        (config.relays[kYellow] == 20 && config.relays[kGreen] == 16))) {
    throw std::invalid_argument("led_yellow_gpio and led_green_gpio must be GPIO16 and GPIO20, without duplicates");
  }
  if (config.relays[kMotorBrake] != 21)
    throw std::invalid_argument("motor_brake_gpio must be GPIO21 (J26/K3)");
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
  request.config.attrs[0].mask = kAllRelays;
  // Preserve the boot LEDs and apply the brake in the same request.
  check(::ioctl(chip_.get(), GPIO_V2_GET_LINE_IOCTL, &request) == 0,
        "Request GPIO16/20/21 (check pin conflicts and GPIO v2 kernel support)");
  relays_.reset(request.fd);
}

Hardware::~Hardware() { stop(); }

// The exclusively held /run/lock file survives node/container restarts within a boot.
// Mark before releasing J26. Only a clean shutdown while healthy and released clears it.
bool Hardware::manualReleaseRequired() const {
  char marker{};
  const auto size = ::pread(lock_.get(), &marker, 1, 0);
  check(size >= 0, "Read J26 release interlock");
  return size != 0 && marker != '0';
}

void Hardware::requireManualRelease(bool required) {
  const char marker = required ? '1' : '0';
  check(::pwrite(lock_.get(), &marker, 1, 0) == 1, "Save J26 release interlock");
}

std::uint64_t Hardware::relayBits(const RelayState &state) const {
  std::uint64_t bits = 0;
  for (std::size_t i = 0; i < state.size(); ++i) {
    if (state[i] == config_.relay_active_high[i]) bits |= 1ULL << i;
  }
  return bits;
}

void Hardware::writeRelays(const RelayState &state, std::uint64_t mask) {
  gpio_v2_line_values values{};
  values.mask = mask;
  values.bits = relayBits(state) & mask;
  check(::ioctl(relays_.get(), GPIO_V2_LINE_SET_VALUES_IOCTL, &values) == 0, "Write relay GPIOs");
  state_ = state;
}

bool Hardware::setRelay(std::size_t index, bool enabled) {
  if (index >= state_.size()) throw std::out_of_range("Invalid relay index");
  if (state_[index] == enabled) return false;
  auto next = state_;
  next[index] = enabled;
  writeRelays(next, 1ULL << index);
  return true;
}

bool Hardware::setStatus(bool ready, bool brake_engaged) {
  const RelayState next{{!ready, ready, brake_engaged}};
  const bool brake_changed = brake_engaged != state_[kMotorBrake];
  const bool leds_changed = next[kYellow] != state_[kYellow] || next[kGreen] != state_[kGreen];
  std::uint64_t mask = leds_changed ? kLedMask : 0;
  if (brake_changed) mask |= 1ULL << kMotorBrake;
  if (mask) writeRelays(next, mask);
  return brake_changed;
}

bool Hardware::stop() noexcept {
  if (relays_.get() < 0) return true;
  // Reapply the brake even after an uncertain write.
  try { writeRelays(kInitialState, kAllRelays); return true; }
  catch (...) { return false; }
}
}  // namespace ist_gpio
