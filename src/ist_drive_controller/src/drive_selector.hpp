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
    bool request(Mode requested, Time now)
    {
        const bool expired = expire_radio(now);
        requested_ = requested;
        return set_mode(radio_fresh(now) ? requested_ : Mode::stop) || expired;
    }

    bool heartbeat(Time now)
    {
        const bool expired = expire_radio(now);
        last_radio_ = now;
        have_radio_ = true;
        return set_mode(requested_) || expired;
    }

    bool expire_radio(Time now)
    {
        if (radio_fresh(now)) return false;
        return set_mode(Mode::stop);
    }

    void command(Mode source, double x, double yaw, Time now)
    {
        if (mode_ != source || !radio_fresh(now)) return;
        velocity_ = std::isfinite(x) && std::isfinite(yaw) ? Velocity{x, yaw} : Velocity{};
        last_command_ = now;
    }

    Velocity output(Time now) const
    {
        if (mode_ == Mode::stop || !radio_fresh(now) ||
            now - last_command_ >= cmd_timeout_) return {};
        return velocity_;
    }

    Mode mode() const { return mode_; }

private:
    bool radio_fresh(Time now) const
    {
        return have_radio_ && now - last_radio_ < radio_timeout_;
    }

    bool set_mode(Mode mode)
    {
        if (mode == mode_) return false;
        mode_ = mode;
        velocity_ = {};
        return true;
    }

    std::chrono::milliseconds radio_timeout_, cmd_timeout_;
    Time last_radio_{}, last_command_{};
    bool have_radio_ = false;
    Mode requested_ = Mode::stop;
    Mode mode_ = Mode::stop;
    Velocity velocity_{};
};

} // namespace ist_drive_controller
