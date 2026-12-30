#include <cmath>
#include <cstdio>

#include "drone/PositionController.h"

static int failures = 0;
#define CHECK(c) do { if (!(c)) { std::printf("FAIL line %d: %s\n", __LINE__, #c); ++failures; } } while (0)

static bool Near(double a, double b, double tol = 1e-9) { return std::fabs(a - b) <= tol; }

int main()
{
    using sim::Vec3;
    const sim::PositionControllerParams params;
    const Vec3 zero{ 0.0, 0.0, 0.0 };
    const double halfPi = std::acos(0.0);

    auto tilt = [&](Vec3 target, Vec3 v, double yaw)
        {
            return sim::ComputeTiltSetpoint(target, zero, v, yaw, params);
        };

    {   // at the target and still: level
        const auto t = tilt(zero, zero, 0.0);
        CHECK(Near(t.roll, 0.0));
        CHECK(Near(t.pitch, 0.0));
    }
    {   // small error ahead: 0.1 m -> 0.05 m/s -> 0.075 m/s^2
        const auto t = tilt({ 0.1, 0.0, 0.0 }, zero, 0.0);
        CHECK(Near(t.pitch, std::atan(0.075 / 9.81)));
        CHECK(Near(t.roll, 0.0));
    }
    {   // target on the left: negative roll
        const auto t = tilt({ 0.0, 1.0, 0.0 }, zero, 0.0);
        CHECK(t.roll < 0.0);
        CHECK(Near(t.pitch, 0.0));
    }
    {   // nose toward +Y: a target at +X is on the right
        const auto t = tilt({ 1.0, 0.0, 0.0 }, zero, halfPi);
        CHECK(t.roll > 0.0);
        CHECK(Near(t.pitch, 0.0));
    }
    {   // moving forward at the target: brake (nose up)
        CHECK(tilt(zero, { 1.0, 0.0, 0.0 }, 0.0).pitch < 0.0);
    }
    {   // far away: acceleration is limited
        CHECK(Near(tilt({ 100.0, 0.0, 0.0 }, zero, 0.0).pitch, std::atan(2.5 / 9.81)));
    }
    {   // far away but already at max speed: no more tilt
        CHECK(Near(tilt({ 100.0, 0.0, 0.0 }, { 2.0, 0.0, 0.0 }, 0.0).pitch, 0.0));
    }
    {   // closed loop with an ideal drone, turned 0.7 rad
        const double yaw = 0.7, dt = 0.002;
        const Vec3 target{ 2.0, -1.0, 0.0 };
        Vec3 p = zero, v = zero;
        for (int i = 0; i < 10000; ++i)   // 20 s
        {
            const auto t = sim::ComputeTiltSetpoint(target, p, v, yaw, params);
            const double forward = 9.81 * std::tan(t.pitch);
            const double left = -9.81 * std::tan(t.roll) / std::cos(t.pitch);
            v.x += (std::cos(yaw) * forward - std::sin(yaw) * left) * dt;
            v.y += (std::sin(yaw) * forward + std::cos(yaw) * left) * dt;
            p.x += v.x * dt;
            p.y += v.y * dt;
        }
        CHECK(Near(p.x, 2.0, 0.01));
        CHECK(Near(p.y, -1.0, 0.01));
    }

    if (failures == 0) std::printf("All PositionControllerTests passed\n");
    return failures == 0 ? 0 : 1;
}