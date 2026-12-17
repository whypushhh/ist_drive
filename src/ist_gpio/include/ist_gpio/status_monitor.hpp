#pragma once

#include <chrono>
#include <map>
#include <optional>
#include <stdexcept>
#include <string>
#include <vector>

namespace ist_gpio {
// An inhibit overrides all release commands. A release is never queued for recovery.
class BrakeInterlock {
 public:
  explicit BrakeInterlock(bool auto_release) : auto_release_(auto_release) {}

  void update(bool ready, bool motor_hold) {
    blocked_ = !ready || motor_hold;
    if (blocked_) {
      engaged_ = true;
    } else if (auto_release_) {
      engaged_ = false;
      auto_release_ = false;
    }
  }

  bool command(bool engage) {
    if (!engage && blocked_) return false;
    auto_release_ = false;  // A deliberate hold at startup also cancels automatic release.
    engaged_ = engage;
    return true;
  }

  bool engaged() const { return engaged_; }
  bool blocked() const { return blocked_; }

 private:
  bool auto_release_;
  bool engaged_{true};
  bool blocked_{true};
};

// Steady time and fresh reports are required; a cached "ready" cannot keep green on.
class StatusMonitor {
 public:
  using Clock = std::chrono::steady_clock;
  using Time = Clock::time_point;
  StatusMonitor(const std::vector<std::string> &components,
                std::chrono::milliseconds timeout, std::chrono::milliseconds settle)
      : timeout_(timeout), settle_(settle) {
    for (const auto &name : components) reports_.emplace(name, Report{});
    if (reports_.empty() || timeout.count() <= 0 || settle.count() < 0)
      throw std::invalid_argument("Invalid LED status monitor configuration");
  }

  void update(const std::string &component, bool healthy, Time now) {
    if (!healthy || !pending(now).empty()) healthy_since_.reset();
    reports_.at(component) = Report{true, healthy, now};
  }

  std::string pending(Time now) const {
    for (const auto &[name, report] : reports_) {
      if (!report.received) return name + ": waiting for startup";
      if (now - report.seen >= timeout_) return name + ": health timeout";
      if (!report.healthy) return name + ": not ready or error";
    }
    return "";
  }

  bool ready(Time now) {
    if (!pending(now).empty()) { healthy_since_.reset(); return false; }
    if (!healthy_since_) healthy_since_ = now;
    return now - *healthy_since_ >= settle_;
  }

 private:
  struct Report { bool received{false}, healthy{false}; Time seen{}; };
  std::map<std::string, Report> reports_;
  std::chrono::milliseconds timeout_, settle_;
  std::optional<Time> healthy_since_;
};
}  // namespace ist_gpio
