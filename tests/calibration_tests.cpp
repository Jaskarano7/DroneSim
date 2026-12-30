#include <cmath>
#include <cstdio>

#include "sensors/Estimator.h"

static int failures = 0;
#define CHECK(c) do { if (!(c)) { std::printf("FAIL line %d: %s\n", __LINE__, #c); ++failures; } } while (0)

int main()
{
    using namespace sensors;

    SensorSuite suite(1);
    Estimator est;
    Truth still;
    still.p_W = { 0, 0, 0.047 };

    est.CalibrateAccel(suite, still);
    CHECK(std::fabs(est.AccelBias().x - 0.05) < 0.015);
    CHECK(std::fabs(est.AccelBias().y + 0.05) < 0.015);
    CHECK(std::fabs(est.AccelBias().z - 0.05) < 0.015);

    est.CalibrateBaro(suite, still, 0.047);
    CHECK(std::fabs(est.BaroBias() - 0.3) < 0.05);

    est.Reset(still.p_W);
    Estimate e;
    for (int i = 0; i < 5000; ++i) e = est.Update(suite.Sample(still), 0.002);
    CHECK(std::fabs(e.p_W.z - 0.047) < 0.07);

    if (failures == 0) std::printf("All CalibrationTests passed\n");
    return failures == 0 ? 0 : 1;
}