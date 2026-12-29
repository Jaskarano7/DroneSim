#include <cmath>
#include <cstdio>

#include "drone/QuadMotors.h"

static int g_failures = 0;

#define CHECK(cond) \
    do { \
        if (!(cond)) { \
            std::printf("FAIL line %d: %s\n", __LINE__, #cond); \
            ++g_failures; \
        } \
    } while (0)

static bool Near(double a, double b)
{
    return std::fabs(a - b) < 1e-9;
}

static void CheckInput(const sim::BodyInput& in, double thrust,
    double tx, double ty, double tz)
{
    CHECK(Near(in.force_B.x, 0.0));
    CHECK(Near(in.force_B.y, 0.0));
    CHECK(Near(in.force_B.z, thrust));
    CHECK(Near(in.torque_B.x, tx));
    CHECK(Near(in.torque_B.y, ty));
    CHECK(Near(in.torque_B.z, tz));
}

int main()
{
    const sim::QuadMotorParams p;
    const double d = 0.225 * std::sqrt(0.5);

    // 600 rad/s -> 3.6 N, 0.036 Nm.  500 rad/s -> 2.5 N, 0.025 Nm
    CHECK(Near(sim::MotorThrust(600.0, p), 3.6));
    CHECK(Near(sim::MotorReactionTorque(600.0, p), 0.036));

    // All equal: thrust only
    CheckInput(sim::ComputeMotorInput({ 600, 600, 600, 600 }, p), 14.4, 0, 0, 0);

    // Left faster: positive roll torque only
    CheckInput(sim::ComputeMotorInput({ 600, 600, 500, 500 }, p), 12.2, 2.2 * d, 0, 0);

    // Rear faster: positive pitch torque only (nose down)
    CheckInput(sim::ComputeMotorInput({ 500, 600, 600, 500 }, p), 12.2, 0, 2.2 * d, 0);

    // CW pair faster: positive yaw torque only (CCW)
    CheckInput(sim::ComputeMotorInput({ 600, 500, 600, 500 }, p), 12.2, 0, 0, 0.022);

    // One motor (FL): checks its position and spin
    CheckInput(sim::ComputeMotorInput({ 600, 0, 0, 0 }, p), 3.6, 3.6 * d, -3.6 * d, 0.036);

    // Hover: m = 1.2 kg, g = 9.81
    const double weight = 1.2 * 9.81;
    const double hover = std::sqrt(weight / 4.0 / p.k_T);
    CheckInput(sim::ComputeMotorInput({ hover, hover, hover, hover }, p), weight, 0, 0, 0);

    // Speed limits
    CHECK(Near(sim::MotorThrust(-100.0, p), 0.0));
    CHECK(Near(sim::MotorThrust(2000.0, p), 10.0));

    if (g_failures == 0) {
        std::printf("All motor tests passed.\n");
        return 0;
    }
    std::printf("%d check(s) failed.\n", g_failures);
    return 1;
}