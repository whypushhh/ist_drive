#pragma once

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

struct HardwareConfig {
  std::string gpio_chip;  // Empty: discover pinctrl-rp1 by label.
  std::array<unsigned, 2> relays{{16, 20}};  // J24/K1, J25/K2; BCM numbering.
  std::array<bool, 2> relay_active_high{{true, true}};
};

class Hardware {
 public:
  explicit Hardware(const HardwareConfig &config);
  ~Hardware();
  void setRelay(std::size_t index, bool enabled);
  void setStatus(bool ready);
  bool stop() noexcept;
 private:
  std::uint64_t relayBits(const std::array<bool, 2> &state) const;
  void writeRelays(const std::array<bool, 2> &state);
  HardwareConfig config_;
  FileDescriptor lock_, chip_, relays_;
  std::array<bool, 2> state_{{true, false}};  // Yellow while starting/stopped; green only when ready.
};

}  // namespace ist_gpio
