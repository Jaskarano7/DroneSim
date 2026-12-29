#include <cmath>
#include <cstdio>

#include "drone/Mixer.h"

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

static void CheckThrusts(const sim::MixerResult& r,
    double fl, double rl, double rr, double fr)
{
    CHECK(Near(r.thrusts[0], fl));
    CHECK(Near(r.thrusts[1], rl));
    CHECK(Near(r.thrusts[2], rr));
    CHECK(Near(r.thrusts[3], fr));
}

int main()
{
    const sim::QuadMotorParams p;
    const double d = 0.225 * std::sqrt(0.5);

    // Thrust only: 12 N -> 3 N each
    const auto level = sim::Mix({ 12.0, { 0.0, 0.0, 0.0 } }, p);
    CheckThrusts(level, 3, 3, 3, 3);
    CHECK(!level.saturated);

    // Roll only: left pair works harder
    CheckThrusts(sim::Mix({ 12.2, { 2.2 * d, 0.0, 0.0 } }, p), 3.6, 3.6, 2.5, 2.5);

    // Round trip: mixer -> motor model gives back the request
    const auto mixed = sim::Mix({ 12.0, { 0.2, -0.15, 0.02 } }, p);
    const auto out = sim::ComputeMotorInput(mixed.speeds, p);
    CHECK(!mixed.saturated);
    CHECK(Near(out.force_B.z, 12.0));
    CHECK(Near(out.torque_B.x, 0.2));
    CHECK(Near(out.torque_B.y, -0.15));
    CHECK(Near(out.torque_B.z, 0.02));

    // A motor would go below 0: shift up, torque kept
    const auto up = sim::Mix({ 8.0, { 12.0 * d, 0.0, 0.0 } }, p);
    CheckThrusts(up, 6, 6, 0, 0);
    CHECK(up.saturated);

    // A motor would go above 10: shift down, torque kept
    const auto down = sim::Mix({ 36.0, { 8.0 * d, 0.0, 0.0 } }, p);
    CheckThrusts(down, 10, 10, 6, 6);
    CHECK(down.saturated);

    // Torque too large: shrunk to what fits
    const auto big = sim::Mix({ 20.0, { 24.0 * d, 0.0, 0.0 } }, p);
    CheckThrusts(big, 10, 10, 0, 0);
    CHECK(big.saturated);

    // Impossible total thrust
    CheckThrusts(sim::Mix({ 100.0, { 0.0, 0.0, 0.0 } }, p), 10, 10, 10, 10);
    CheckThrusts(sim::Mix({ -5.0, { 0.0, 0.0, 0.0 } }, p), 0, 0, 0, 0);

    if (g_failures == 0) {
        std::printf("All mixer tests passed.\n");
        return 0;
    }
    std::printf("%d check(s) failed.\n", g_failures);
    return 1;
}