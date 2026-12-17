#pragma once

#include <chrono>
#include <cmath>
#include <string>

namespace ist_drive_controller {
using Clock = std::chrono::steady_clock;
using Time = Clock::time_point;

enum class Mode { stop, joy, navigation };
struct Velocity { double x{}, yaw{}; };

inline Mode parse_mode(const std::string& s)
{
    if (s == "joy") return Mode::joy;
    if (s == "navigation") return Mode::navigation;
    return Mode::stop;
}

class DriveSelector {
public:
    DriveSelector(std::chrono::milliseconds radio_timeout, std::chrono::milliseconds cmd_timeout)
        : radio_timeout_(radio_timeout), cmd_timeout_(cmd_timeout) {}

    // Returns true when the caller must publish a zero before forwarding new input.
    bool request(Mode requested)
    {
        if (mode_ == requested) return false;
        mode_ = requested;
        velocity_ = {};
        return true;
    }

    void heartbeat(Time now)
    {
        // Reconnecting must not revive a stick command from before the gap.
        if (mode_ == Mode::joy && !radio_fresh(now)) velocity_ = {};
        last_radio_ = now;
        have_radio_ = true;
    }

    void command(Mode source, double x, double yaw, Time now)
    {
        if (mode_ != source || !input_enabled(now)) return;
        velocity_ = std::isfinite(x) && std::isfinite(yaw) ? Velocity{x, yaw} : Velocity{};
        last_command_ = now;
    }

    Velocity output(Time now) const
    {
        if (!input_enabled(now) || now - last_command_ >= cmd_timeout_) return {};
        return velocity_;
    }

    Mode mode() const { return mode_; }

private:
    bool radio_fresh(Time now) const
    {
        return have_radio_ && now - last_radio_ < radio_timeout_;
    }

    bool input_enabled(Time now) const
    {
        return mode_ == Mode::navigation || (mode_ == Mode::joy && radio_fresh(now));
    }

    std::chrono::milliseconds radio_timeout_, cmd_timeout_;
    Time last_radio_{}, last_command_{};
    bool have_radio_ = false;
    Mode mode_ = Mode::stop;
    Velocity velocity_{};
};

} // namespace ist_drive_controller
