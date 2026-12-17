#pragma once

#include <ist_drive_interfaces/motor_fault_latch.hpp>

#include <array>
#include <cstddef>
#include <cstdint>
#include <string>

namespace ist_gpio {

// GPIO ownership follows descriptor lifetime, as in farmily_gpio.
class FileDescriptor {
 public:
  explicit FileDescriptor(int value = -1) : value_(value) {}
  ~FileDescriptor();
  FileDescriptor(const FileDescriptor &) = delete;
  FileDescriptor &operator=(const FileDescriptor &) = delete;
  void reset(int value);
  int get() const { return value_; }
 private:
  int value_;
};

enum RelayIndex : std::size_t { kYellow, kGreen, kMotorBrake, kRelayCount };
using RelayState = std::array<bool, kRelayCount>;
inline constexpr RelayState kInitialState{{true, false, true}};  // Yellow, brake engaged.

struct HardwareConfig {
  std::string gpio_chip;  // Empty: discover pinctrl-rp1 by label.
  std::array<unsigned, kRelayCount> relays{{16, 20, 21}};  // J24/K1, J25/K2, J26/K3 (BCM).
  RelayState relay_active_high{{true, true, false}};
};

class Hardware {
 public:
  explicit Hardware(const HardwareConfig &config);
  ~Hardware();
  bool setRelay(std::size_t index, bool enabled);  // True when the output changed.
  bool setStatus(bool ready, bool brake_engaged);  // Returns whether J26 changed.
  bool motorFaultLatched() const { return lock_.latched(); }
  bool stop() noexcept;
 private:
  std::uint64_t relayBits(const RelayState &state) const;
  void writeRelays(const RelayState &state, std::uint64_t mask);
  HardwareConfig config_;
  ist_drive_interfaces::MotorFaultLatch lock_;
  FileDescriptor chip_, relays_;
  RelayState state_ = kInitialState;
};

}  // namespace ist_gpio
