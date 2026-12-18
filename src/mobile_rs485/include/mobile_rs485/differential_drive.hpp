#pragma once

#include <algorithm>
#include <array>
#include <cmath>

namespace mobile_rs485 {

// Wheel surface speeds in m/s, ordered FL, FR, RL, RR.
inline std::array<double, 4> differential_speeds(double vx, double wz, double track,
                                                 double max_speed, double turn_priority = 0.0)
{
    long double linear = vx;
    long double turn = static_cast<long double>(wz) * track / 2;
    const auto peak = std::abs(linear) + std::abs(turn);
    if (peak > max_speed) {
        // Blend curvature-preserving scaling with reserving wheel speed for yaw first.
        const auto proportional = std::abs(linear) * (max_speed / peak);
        const auto yaw_first = std::max(0.0L, max_speed - std::abs(turn));
        const auto forward = proportional + turn_priority * (yaw_first - proportional);
        linear = std::copysign(forward, linear);
        turn = std::copysign(max_speed - forward, turn);
    }
    const double left = linear - turn, right = linear + turn;
    return {left, right, left, right};
}

// During a moving turn, both sides follow the outer wheel's direction.
inline bool keep_inner_moving(std::array<double, 4>& speeds, double vx, double wz,
                              double rpm_per_mps, int stop_rpm, int turn_rpm)
{
    if (vx == 0 || wz == 0) return false;
    // Full yaw priority can consume all forward speed. Use the original travel direction.
    const int inner = std::signbit(vx) == std::signbit(wz) ? 0 : 1;
    const double outer = speeds[1 - inner];
    if (std::abs(outer) * rpm_per_mps < stop_rpm) return false;
    // Avoid rounding below the STOP threshold on conversion back to RPM.
    const double floor = std::nextafter(turn_rpm / rpm_per_mps, INFINITY);
    if (std::signbit(speeds[inner]) != std::signbit(outer) || std::abs(speeds[inner]) < floor)
        speeds[inner] = speeds[inner + 2] = std::copysign(std::min(floor, std::abs(outer)), outer);
    return true;
}

} // namespace mobile_rs485
