#include <cmath>
#include <cstdio>

#include "drone/MotorLag.h"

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

int main()
{
    const sim::QuadMotorParams p;
    const sim::MotorSpeeds cmd{ 1000, 1000, 1000, 1000 };

    // Step up: after one time constant (25 x 0.002 s) = 63.2 %
    sim::MotorLag lag(0.05);
    for (int i = 0; i < 25; ++i) {
        lag.Update(cmd, 0.002, p);
    }
    const double expected = 1000.0 * (1.0 - std::exp(-1.0));
    for (double w : lag.Speeds()) {
        CHECK(Near(w, expected));
    }

    // Same time in one big step gives the same answer
    sim::MotorLag oneStep(0.05);
    CHECK(Near(oneStep.Update(cmd, 0.05, p)[0], expected));

    // Step down from 600 to 200
    sim::MotorLag down(0.05);
    down.Reset({ 600, 600, 600, 600 });
    CHECK(Near(down.Update({ 200, 200, 200, 200 }, 0.05, p)[0],
        200.0 + 400.0 * std::exp(-1.0)));

    // A huge step must not overshoot
    sim::MotorLag big(0.1);
    const double w = big.Update({ 400, 400, 400, 400 }, 0.25, p)[0];
    CHECK(w > 0.0 && w < 400.0);

    // Command above the limit is clamped
    sim::MotorLag clamped(0.05);
    CHECK(clamped.Update({ 5000, 5000, 5000, 5000 }, 10.0, p)[0] <= p.maxSpeed);

    // Zero lag means instant
    sim::MotorLag instant(0.0);
    CHECK(Near(instant.Update(cmd, 0.002, p)[0], 1000.0));

    if (g_failures == 0) {
        std::printf("All motor lag tests passed.\n");
        return 0;
    }
    std::printf("%d check(s) failed.\n", g_failures);
    return 1;
}