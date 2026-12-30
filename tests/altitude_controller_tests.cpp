#include <cmath>
#include <cstdio>

#include "drone/AltitudeController.h"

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

static void TestFeedforwardPAndD()
{
    sim::AltitudeController c;
    const sim::Quat level;
    CHECK(Near(c.Update(1.0, 1.0, 0.0, level, 1.2, 0.0), 11.772));
    CHECK(Near(c.Update(2.0, 1.0, 0.0, level, 1.2, 0.0), 17.772));
    CHECK(Near(c.Update(1.0, 1.0, 1.0, level, 1.2, 0.0), 6.772));
}

static void TestIntegralAndReset()
{
    sim::AltitudeController c;
    const sim::Quat level;

    c.Update(3.0, 1.0, 0.0, level, 1.2, 0.5);
    CHECK(Near(c.Integral(), 1.5));

    c.Update(3.0, 1.0, 0.0, level, 1.2, 100.0);
    CHECK(Near(c.Integral(), 5.0));

    c.Update(-1.0, 1.0, 0.0, level, 1.2, 100.0);
    CHECK(Near(c.Integral(), -5.0));

    c.Reset();
    CHECK(Near(c.Integral(), 0.0));
}

static void TestTiltAndOutputLimits()
{
    sim::AltitudeController c;
    const sim::Quat tilted = sim::QuatFromAxisAngle({ 1.0, 0.0, 0.0 }, 0.3);

    CHECK(Near(c.Update(1.0, 1.0, 0.0, tilted, 1.2, 0.0), 11.772 / std::cos(0.3)));
    CHECK(Near(c.Update(100.0, 1.0, 0.0, sim::Quat{}, 1.2, 0.0), 24.0));
    CHECK(Near(c.Update(-100.0, 1.0, 0.0, sim::Quat{}, 1.2, 0.0), 0.0));
}

// Vertical motion with motor lag. trueMass may differ from the controller's mass.
static void Simulate(double trueMass, double zDes, double seconds,
    double& z, double& peak, double& integral)
{
    sim::AltitudeController c;
    const double dt = 0.002, T = 0.05;
    double vz = 0.0;
    double thrust = trueMass * 9.81;
    z = 1.0;
    peak = z;

    const int steps = static_cast<int>(seconds / dt);
    for (int i = 0; i < steps; ++i) {
        const double cmd = c.Update(zDes, z, vz, sim::Quat{}, 1.2, dt);
        thrust += (dt / T) * (cmd - thrust);
        vz += (thrust / trueMass - 9.81) * dt;
        z += vz * dt;
        if (z > peak) peak = z;
    }
    integral = c.Integral();
}

static void TestStepResponse()
{
    double z = 0.0, peak = 0.0, integral = 0.0;
    Simulate(1.2, 2.0, 10.0, z, peak, integral);
    CHECK(Near(z, 2.0, 0.03));
    CHECK(peak < 2.2);
}

static void TestIntegralFixesWrongMass()
{
    double z = 0.0, peak = 0.0, integral = 0.0;
    Simulate(1.5, 1.0, 20.0, z, peak, integral);
    CHECK(Near(z, 1.0, 0.01));
    CHECK(Near(integral, 0.3 * 9.81, 0.05));
}

int main()
{
    TestFeedforwardPAndD();
    TestIntegralAndReset();
    TestTiltAndOutputLimits();
    TestStepResponse();
    TestIntegralFixesWrongMass();

    if (g_failures == 0) {
        std::printf("All altitude controller tests passed.\n");
        return 0;
    }
    std::printf("%d check(s) failed.\n", g_failures);
    return 1;
}