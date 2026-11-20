#pragma once

#include <algorithm>
#include <array>
#include <cmath>

namespace mobile_rs485 {

// Wheel RPM in vehicle coordinates, ordered FL, FR, RL, RR.
inline std::array<float, 4> differential_rpms(double vx, double wz, double track,
                                              double radius, double max_wheel_rpm)
{
    const long double turn = static_cast<long double>(wz) * track / 2;
    const long double rpm_per_mps = 60 / (2 * std::acos(-1.0L) * radius);
    const auto left = (vx - turn) * rpm_per_mps;
    const auto right = (vx + turn) * rpm_per_mps;
    const auto peak = std::max(std::abs(left), std::abs(right));
    const auto scale = peak > max_wheel_rpm ? max_wheel_rpm / peak : 1.0L;
    return {float(left * scale), float(right * scale), float(left * scale), float(right * scale)};
}

} // namespace mobile_rs485
