#pragma once

#include <algorithm>
#include <array>
#include <cmath>

namespace mobile_rs485 {

// Signed wheel surface speeds in vehicle coordinates (FL, FR, RL, RR).
using WheelSpeeds = std::array<double, 4>;

struct ProfileLimits {
    double accel, decel, reverse_decel, stop_decel;  // m/s²
    double jerk;                                    // m/s³
    double stop_speed{};                            // m/s at the minimum motor RPM
    double stop_approach_speed{};                   // m/s, zero disables the low-speed ramp
    double stop_approach_decel{};                   // m/s²
};

struct WheelMotion {
    double speed{};  // m/s
    double accel{};  // m/s²
};
using Motion = std::array<WheelMotion, 4>;

// Leave enough speed difference to ramp acceleration back to 'end_accel'.
// Solve remaining Δv = a * dt + (a² - end_accel²) / (2 * jerk).
inline double braking_limit(double delta_v, double end_accel, double jerk, double dt)
{
    const double step = jerk * dt;
    return std::sqrt(step * step + end_accel * end_accel + 2 * jerk * delta_v) - step;
}

inline Motion advance_profile(const Motion& current, const WheelSpeeds& target,
                              const ProfileLimits& limits, bool stopping, double elapsed)
{
    Motion next{};
    if (!stopping && limits.accel == 0) {
        for (size_t i = 0; i < next.size(); ++i) next[i].speed = target[i];
        return next;
    }
    // A slow bus must not turn a delayed callback into a large command jump.
    const double dt = std::clamp(elapsed, 0.0, 0.1);
    if (dt == 0) return current;
    constexpr double epsilon = 1e-7;  // m/s

    // Use one interpolation rate so the four wheels follow the same curve.
    WheelSpeeds delta{};
    double rate = 1.0 / dt;
    for (size_t i = 0; i < current.size(); ++i) {
        const double v = current[i].speed;
        delta[i] = target[i] - v;
        const double gap = std::abs(delta[i]);
        if (gap < epsilon) continue;

        double limit = limits.accel;
        if (stopping) {
            limit = limits.stop_decel;
        } else if (v * target[i] < 0) {
            // Cross zero without a dwell. Ease back to the acceleration limit before crossing.
            const double crossing = braking_limit(std::abs(v), limits.accel, limits.jerk, dt);
            limit = std::min(limits.reverse_decel, std::max(limits.accel, crossing));
        } else if (std::abs(target[i]) < std::abs(v)) {
            limit = limits.decel;
        }
        // On a normal stop, ease off toward the last usable speed before the
        // driver switches to brake mode. Keep a finite step through that band
        // so we still cross the STOP threshold without a low-speed hold.
        const double approach_gap = stopping && gap > limits.stop_speed
            ? std::max(gap - limits.stop_speed, limits.stop_speed) : gap;
        const double approach = braking_limit(approach_gap, 0, limits.jerk, dt);
        rate = std::min(rate, std::min(limit, approach) / gap);
    }

    // Start easing off BEFORE entering the low-speed band. Use the fastest
    // wheel so a slow inside wheel cannot prolong a high-speed stop in a turn.
    if (stopping && limits.stop_approach_speed > limits.stop_speed) {
        double peak = 0;
        for (const auto& wheel : current) peak = std::max(peak, std::abs(wheel.speed));
        if (peak > limits.stop_speed) {
            const double slow = limits.stop_approach_decel;
            const double remaining = std::max(0.0, peak - limits.stop_approach_speed);
            const double entry = std::max(slow, braking_limit(remaining, slow, limits.jerk, dt));
            // Keep a quarter of the minimum speed as a finite gap so the
            // profile crosses STOP instead of approaching it indefinitely.
            const double final_gap = std::max(peak - limits.stop_speed, limits.stop_speed / 4);
            const double finish = braking_limit(final_gap, 0, limits.jerk, dt);
            rate = std::min(rate, std::min(entry, finish) / peak);
        }
    }

    // Limit the largest acceleration change, including when a moving target changes direction.
    double max_change = 0;
    for (size_t i = 0; i < current.size(); ++i)
        max_change = std::max(max_change, std::abs(delta[i] * rate - current[i].accel));
    const double blend = max_change > 0 ? std::min(1.0, limits.jerk * dt / max_change) : 1.0;

    for (size_t i = 0; i < current.size(); ++i) {
        const auto [v, a] = current[i];
        const double accel = a + blend * (delta[i] * rate - a);
        // When the stick jumps, hold the speed while opposing acceleration unwinds.
        const double speed = std::clamp(v + accel * dt, std::min(v, target[i]), std::max(v, target[i]));
        next[i] = {std::abs(target[i] - speed) < epsilon ? target[i] : speed, accel};
    }
    return next;
}

} // namespace mobile_rs485
