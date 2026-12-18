#pragma once

#include <algorithm>
#include <array>
#include <cmath>
#include <cstddef>
#include <cstdint>
#include <optional>
#include <string>

namespace radiolink_joy {

struct Frame {
    std::array<uint16_t, 8> channels{};
    bool signal_lost{};
};

// R8EF uses 25-byte SBUS frames without a checksum. During sync, a header and
// footer can also occur inside channel data. Confirm the same phase twice.
class Decoder {
public:
    std::optional<Frame> push(uint8_t byte)
    {
        bytes_[next_] = byte;
        next_ = (next_ + 1) % bytes_.size();
        if (count_ < bytes_.size()) ++count_;
        if (until_frame_ > 0 && --until_frame_ > 0) return {};
        if (count_ < bytes_.size() || !valid_at(0) || !valid_at(25)) return {};

        until_frame_ = 25;
        Frame frame;
        for (std::size_t ch = 0; ch < frame.channels.size(); ++ch) {
            const std::size_t start = 11 * ch;
            const std::size_t i = 26 + start / 8;
            const uint32_t word = at(i) | (uint32_t(at(i + 1)) << 8) | (uint32_t(at(i + 2)) << 16);
            frame.channels[ch] = (word >> (start % 8)) & 0x7ff;
        }
        frame.signal_lost = (at(48) & 0x0c) != 0;
        return frame;
    }

private:
    uint8_t at(std::size_t offset) const { return bytes_[(next_ + offset) % bytes_.size()]; }

    bool valid_at(std::size_t start) const
    {
        return at(start) == 0x0f && (at(start + 23) & 0xf0) == 0 && at(start + 24) == 0;
    }

    std::array<uint8_t, 50> bytes_{};
    std::size_t next_{}, count_{}, until_frame_{};
};

struct Mapping {
    // One-based labels match the transmitter configuration.
    int forward = 2, turn = 4, swb = 5, swa = 7, vrb = 6;
    int low = 172, center = 992, high = 1811;
    bool invert_forward = false, invert_turn = true, invert_vrb = false;
    bool swb_up_is_low = true, swa_up_is_low = true;
    double deadzone = 0.05, endpoint_margin = 0.05;
    double min_linear = 0.05, max_linear = 0.5;
    double min_angular = 0.07, max_angular = 1.0;

    double axis(int raw) const
    {
        const auto span = raw < center ? center - low : high - center;
        return std::clamp(double(raw - center) / span, -1.0, 1.0);
    }

    // Allow for transmitters that fall short of the nominal SBUS endpoints.
    double travel(double value, double start) const
    {
        return std::clamp((value - start) / (1 - endpoint_margin - start), 0.0, 1.0);
    }

    double stick(int raw, bool invert) const
    {
        const auto x = axis(raw) * (invert ? -1 : 1);
        return std::copysign(travel(std::abs(x), deadzone), x);
    }
};

struct Controls {
    // A missing SWB reading leaves the last selection unchanged.
    std::optional<std::string> mode;
    double linear{}, angular{};
    bool swa{};
};

inline Controls map_controls(const Frame& frame, const Mapping& m)
{
    if (frame.signal_lost) return {};
    const auto& ch = frame.channels;
    const double swb = m.axis(ch[m.swb - 1]) * (m.swb_up_is_low ? -1 : 1);
    const bool joy = swb > 0.5;
    const char* mode = joy ? "joy" : (swb < -0.5 ? "navigation" : "stop");
    const double vrb = m.axis(ch[m.vrb - 1]) * (m.invert_vrb ? -1 : 1);
    const double scale = m.travel((vrb + 1) / 2, m.endpoint_margin);
    const double linear_limit = m.min_linear + (m.max_linear - m.min_linear) * scale;
    const double angular_limit = m.min_angular + (m.max_angular - m.min_angular) * scale;
    return {mode, joy ? m.stick(ch[m.forward - 1], m.invert_forward) * linear_limit : 0,
                  joy ? m.stick(ch[m.turn - 1], m.invert_turn) * angular_limit : 0,
                  m.axis(ch[m.swa - 1]) * (m.swa_up_is_low ? -1 : 1) > 0};
}

} // namespace radiolink_joy
