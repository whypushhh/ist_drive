#pragma once

#include <algorithm>
#include <array>
#include <cmath>

namespace mobile_rs485 {

// Wheel surface speeds in m/s, ordered FL, FR, RL, RR.
inline std::array<double, 4> differential_speeds(double vx, double wz, double track, double max_speed)
{
    const long double turn = static_cast<long double>(wz) * track / 2;
    const auto left = vx - turn;
    const auto right = vx + turn;
    const auto peak = std::max(std::abs(left), std::abs(right));
    const auto scale = peak > max_speed ? max_speed / peak : 1.0L;
    return {double(left * scale), double(right * scale), double(left * scale), double(right * scale)};
}

} // namespace mobile_rs485
