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

// During a moving turn, both sides follow the outer wheel's direction.
inline bool keep_inner_moving(std::array<double, 4>& speeds, double rpm_per_mps,
                              int stop_rpm, int turn_rpm)
{
    const double left = std::abs(speeds[0]), right = std::abs(speeds[1]);
    // Equal magnitudes mean straight travel, an in-place turn or a full stop.
    if (left == right || std::max(left, right) * rpm_per_mps < stop_rpm) return false;

    const int inner = left < right ? 0 : 1;
    const double outer = speeds[1 - inner];
    // Avoid rounding below the STOP threshold on conversion back to RPM.
    const double floor = std::nextafter(turn_rpm / rpm_per_mps, INFINITY);
    if (std::signbit(speeds[inner]) != std::signbit(outer) || std::abs(speeds[inner]) < floor)
        speeds[inner] = speeds[inner + 2] = std::copysign(std::min(floor, std::abs(outer)), outer);
    return true;
}

} // namespace mobile_rs485
