#include <cmath>
#include <cstdio>

#include "drone/AttitudeController.h"
#include "drone/RateController.h"

static int g_failures = 0;

#define CHECK(cond)                                                        \
    do {                                                                   \
        if (!(cond)) {                                                     \
            std::printf("FAIL %s:%d  %s\n", __FILE__, __LINE__, #cond);    \
            ++g_failures;                                                  \
        }                                                                  \
    } while (0)

static bool Near(double a, double b, double tol = 1e-9)
{
    return std::fabs(a - b) <= tol;
}

static sim::Quat Roll(double a) { return sim::QuatFromAxisAngle({ 1.0, 0.0, 0.0 }, a); }
static sim::Quat Pitch(double a) { return sim::QuatFromAxisAngle({ 0.0, 1.0, 0.0 }, a); }
static sim::Quat Yaw(double a) { return sim::QuatFromAxisAngle({ 0.0, 0.0, 1.0 }, a); }

static void TestGainAndSign()
{
    const sim::AttitudeControllerParams params;

    const sim::Vec3 a = sim::ComputeRateSetpoint({ 0.1, 0.0, 0.0 }, sim::Quat{}, params);
    CHECK(Near(a.x, 0.4));
    CHECK(Near(a.y, 0.0));
    CHECK(Near(a.z, 0.0));

    CHECK(Near(sim::ComputeRateSetpoint({}, Roll(0.3), params).x, -1.2));
    CHECK(Near(sim::ComputeRateSetpoint({}, Pitch(0.2), params).y, -0.8));
}

static void TestLimits()
{
    const sim::AttitudeControllerParams params;

    // angle limit: 1.0 rad is cut to 0.35, so 4 * 0.35 = 1.4
    CHECK(Near(sim::ComputeRateSetpoint({ 1.0, 0.0, 0.0 }, sim::Quat{}, params).x, 1.4));
    CHECK(Near(sim::ComputeRateSetpoint({ 0.0, -1.0, 0.0 }, sim::Quat{}, params).y, -1.4));

    // rate limit: 4 * 0.7 = 2.8 is cut to 2.0
    CHECK(Near(sim::ComputeRateSetpoint({ 0.35, 0.0, 0.0 }, Roll(-0.35), params).x, 2.0));
}

static void TestYaw()
{
    const sim::AttitudeControllerParams params;

    CHECK(Near(sim::ComputeRateSetpoint({ 0.0, 0.0, 1.0 }, sim::Quat{}, params).z, 1.0));

    // Heading must not change which body axis corrects a roll tilt.
    const sim::Vec3 r = sim::ComputeRateSetpoint({}, Yaw(1.5) * Roll(0.2), params);
    CHECK(Near(r.x, -0.8));
    CHECK(Near(r.y, 0.0));
}

// Both loops together on the roll axis, with a simple torque lag, for 2 s.
static void TestCascadeRollSettles()
{
    const sim::AttitudeControllerParams attitude;
    const sim::RateControllerParams rate;
    const double I = 0.012, T = 0.05, dt = 0.002;

    double phi = 0.0, omega = 0.0, torque = 0.0, peak = 0.0;

    for (int i = 0; i < 1000; ++i) {
        const sim::Vec3 omegaDes = sim::ComputeRateSetpoint({ 0.3, 0.0, 0.0 }, Roll(phi), attitude);
        const double cmd = sim::ComputeRateTorque(omegaDes, { omega, 0.0, 0.0 }, rate).x;
        torque += (dt / T) * (cmd - torque);
        omega += (torque / I) * dt;
        phi += omega * dt;
        if (phi > peak) peak = phi;
    }

    CHECK(Near(phi, 0.3, 0.005));
    CHECK(peak < 0.33);
}

int main()
{
    TestGainAndSign();
    TestLimits();
    TestYaw();
    TestCascadeRollSettles();

    if (g_failures == 0) {
        std::printf("All attitude controller tests passed.\n");
        return 0;
    }
    std::printf("%d check(s) failed.\n", g_failures);
    return 1;
}