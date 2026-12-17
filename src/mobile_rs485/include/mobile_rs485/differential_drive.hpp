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

// Apply only when one side would stop and the other would run.
inline bool keep_inner_moving(std::array<double, 4>& speeds, double rpm_per_mps,
                              int stop_rpm, int turn_rpm)
{
    const int inner = std::abs(speeds[0]) < std::abs(speeds[1]) ? 0 : 1;
    const double outer = speeds[1 - inner];
    if (std::abs(speeds[inner]) * rpm_per_mps >= stop_rpm ||
        std::abs(outer) * rpm_per_mps < stop_rpm) return false;

    // Avoid rounding below the STOP threshold on conversion back to RPM.
    const double floor = std::nextafter(turn_rpm / rpm_per_mps, INFINITY);
    speeds[inner] = speeds[inner + 2] = std::copysign(std::min(floor, std::abs(outer)), outer);
    return true;
}

} // namespace mobile_rs485
