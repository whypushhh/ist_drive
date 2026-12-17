#pragma once

#include <cerrno>
#include <fcntl.h>
#include <system_error>
#include <unistd.h>

namespace ist_drive_interfaces {

// Shared by the motor and GPIO processes on the same host. Only GPIO takes
// flock for relay ownership. The motor records a fault synchronously, even
// during startup or shutdown when ROS delivery cannot be relied on.
class MotorFaultLatch {
 public:
  explicit MotorFaultLatch(bool required = true, const char *path = "/run/lock/ist_gpio.lock")
      : fd_(::open(path, O_RDWR | O_CLOEXEC | O_NOFOLLOW)) {
    // Motor-only development can run without the host GPIO setup service.
    if (fd_ < 0 && (required || errno != ENOENT))
      throw std::system_error(errno, std::generic_category(), path);
  }
  ~MotorFaultLatch() { if (fd_ >= 0) ::close(fd_); }
  MotorFaultLatch(const MotorFaultLatch &) = delete;
  MotorFaultLatch &operator=(const MotorFaultLatch &) = delete;

  int fd() const { return fd_; }

  bool latched() const {
    if (fd_ < 0) return false;
    char marker{};
    ssize_t n;
    do { n = ::pread(fd_, &marker, 1, 0); } while (n < 0 && errno == EINTR);
    if (n < 0) throw std::system_error(errno, std::generic_category(), "Read motor fault latch");
    // An empty file is a fresh boot. Legacy '0'/'1' tracked normal brake
    // releases and cannot identify a motor fault. Unknown markers inhibit.
    return n != 0 && marker != '0' && marker != '1';
  }

  // A host reboot recreates /run/lock. No node ever clears a recorded fault.
  bool latch() const noexcept {
    if (fd_ < 0) return false;
    ssize_t n;
    do { n = ::pwrite(fd_, "F", 1, 0); } while (n < 0 && errno == EINTR);
    return n == 1;
  }

 private:
  const int fd_;
};

}  // namespace ist_drive_interfaces
