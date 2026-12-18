#include "mobile_rs485/differential_drive.hpp"

#include <gtest/gtest.h>

namespace mobile_rs485 {
namespace {
constexpr double track = 0.71;
const double rpm_per_mps = 60 * 40 / (2 * std::acos(-1.0) * 0.1778);
const double limit = 3000 / rpm_per_mps;

TEST(DifferentialDrive, FullThrottleAndSteering)
{
    const auto original = differential_speeds(1.4, 3.5, track, limit, 0.0);
    EXPECT_NEAR(original[0] * rpm_per_mps, 179, 0.5);
    for (double vx : {-1.4, 1.4}) {
        for (double wz : {-3.5, 3.5}) {
            const auto wheels = differential_speeds(vx, wz, track, limit, 0.21);
            const int inner = vx * wz > 0 ? 0 : 1;
            EXPECT_NEAR(wheels[inner] * rpm_per_mps, -std::copysign(350, vx), 0.5);
            EXPECT_DOUBLE_EQ(wheels[1 - inner], std::copysign(limit, vx));
            EXPECT_NEAR((wheels[1] - wheels[0]) / track, std::copysign(2.2, wz), 0.005);
            EXPECT_EQ(wheels[0], wheels[2]);
            EXPECT_EQ(wheels[1], wheels[3]);
        }
    }
}

TEST(DifferentialDrive, UnchangedWithinLimitsAndOnSingleAxis)
{
    for (double priority : {0.0, 0.21, 1.0}) {
        const auto arc = differential_speeds(0.6, 1.0, track, limit, priority);
        EXPECT_DOUBLE_EQ(arc[0], 0.6 - track / 2);
        EXPECT_DOUBLE_EQ(arc[1], 0.6 + track / 2);
        for (double vx : {0.0, 1.4}) {
            for (double wz : {0.0, 3.5, 5.0}) {
                if (vx && wz) continue;
                auto wheels = differential_speeds(vx, wz, track, limit, priority);
                EXPECT_EQ(wheels, differential_speeds(vx, wz, track, limit, 0.0));
                EXPECT_FALSE(keep_inner_moving(wheels, vx, wz, rpm_per_mps, 10, 50));
            }
        }
    }
}

TEST(DifferentialDrive, MinimumRpmOverridesYawPriorityOnlyOnMovingTurns)
{
    for (double vx : {-1.4, 1.4}) {
        for (double wz : {3.5, 5.0}) {
            auto wheels = differential_speeds(vx, wz, track, limit, 1.0);
            EXPECT_NEAR((wheels[1] - wheels[0]) / track, std::min(wz, 2 * limit / track), 1e-9);
            ASSERT_TRUE(keep_inner_moving(wheels, vx, wz, rpm_per_mps, 10, 50));
            const int inner = vx > 0 ? 0 : 1;
            EXPECT_NEAR(wheels[inner] * rpm_per_mps, std::copysign(50, vx), 1e-9);
            EXPECT_DOUBLE_EQ(wheels[1 - inner], std::copysign(limit, vx));
        }
    }
}
} // namespace
} // namespace mobile_rs485
