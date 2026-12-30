#include <cmath>
#include <cstdio>

#include "drone/RateController.h"

static int g_failures = 0;

#define CHECK(cond)                                                        \
    do {                                                                   \
        if (!(cond)) {                                                     \
            std::printf("FAIL %s:%d  %s\n", __FILE__, __LINE__, #cond);    \
            ++g_failures;                                                  \
        }                                                                  \
    } while (0)

static bool Near(double a, double b, double tol = 1e-12)
{
    return std::fabs(a - b) <= tol;
}

static void TestZeroErrorGivesZeroTorque()
{
    const sim::RateControllerParams params;
    const sim::Vec3 rate{ 1.0, -2.0, 0.5 };
    const sim::Vec3 t = sim::ComputeRateTorque(rate, rate, params);
    CHECK(Near(t.x, 0.0));
    CHECK(Near(t.y, 0.0));
    CHECK(Near(t.z, 0.0));
}

static void TestGainAndSignPerAxis()
{
    const sim::RateControllerParams params;

    const sim::Vec3 roll = sim::ComputeRateTorque({ 1.0, 0.0, 0.0 }, {}, params);
    CHECK(Near(roll.x, 0.12));
    CHECK(Near(roll.y, 0.0));
    CHECK(Near(roll.z, 0.0));

    const sim::Vec3 pitch = sim::ComputeRateTorque({}, { 0.0, 2.0, 0.0 }, params);
    CHECK(Near(pitch.y, -0.24));

    const sim::Vec3 yaw = sim::ComputeRateTorque({ 0.0, 0.0, 0.2 }, {}, params);
    CHECK(Near(yaw.z, 0.044));
}

static void TestTorqueLimit()
{
    const sim::RateControllerParams params;
    CHECK(Near(sim::ComputeRateTorque({ 0.0, 0.0, 4.0 }, {}, params).z, 0.08));
    CHECK(Near(sim::ComputeRateTorque({ 0.0, 0.0, -4.0 }, {}, params).z, -0.08));
}

// One axis (roll) with a simple torque lag, run for 1 s.
static void TestRollRateSettlesWithLag()
{
    const sim::RateControllerParams params;
    const double I = 0.012;   // [kg*m^2]
    const double T = 0.05;    // [s]
    const double dt = 0.002;  // [s]

    double omega = 0.0;
    double torque = 0.0;
    double peak = 0.0;

    for (int i = 0; i < 500; ++i) {
        const double cmd = sim::ComputeRateTorque({ 1.0, 0.0, 0.0 }, { omega, 0.0, 0.0 }, params).x;
        torque += (dt / T) * (cmd - torque);
        omega += (torque / I) * dt;
        if (omega > peak) peak = omega;
    }

    CHECK(Near(omega, 1.0, 0.01));
    CHECK(peak < 1.1);        // less than 10 % overshoot
}

int main()
{
    TestZeroErrorGivesZeroTorque();
    TestGainAndSignPerAxis();
    TestTorqueLimit();
    TestRollRateSettlesWithLag();

    if (g_failures == 0) {
        std::printf("All rate controller tests passed.\n");
        return 0;
    }
    std::printf("%d check(s) failed.\n", g_failures);
    return 1;
}