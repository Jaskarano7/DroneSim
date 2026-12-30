#include <cmath>
#include <cstdio>
#include "../src/sensors/Estimator.h"

static int failures = 0;
#define CHECK(c) do { if (!(c)) { std::printf("FAIL line %d: %s\n", __LINE__, #c); ++failures; } } while (0)

static bool Near(double a, double b, double tol = 1e-9) { return std::fabs(a - b) <= tol; }

int main() {
    using namespace sensors;
    const double dt = 0.002;

    {   // bias only
        ScalarSensor s(0.5, 0.0, 0, 1, 1);
        CHECK(Near(s.Sample(10.0), 10.5));
    }
    {   // same seed gives the same numbers
        ScalarSensor a(0, 0.1, 0, 1, 7), b(0, 0.1, 0, 1, 7);
        for (int i = 0; i < 100; ++i) CHECK(a.Sample(1.0) == b.Sample(1.0));
    }
    {   // noise averages to zero and has the right size
        ScalarSensor s(0.0, 0.2, 0, 1, 3);
        double sum = 0, sq = 0;
        const int n = 20000;
        for (int i = 0; i < n; ++i) { const double v = s.Sample(0.0); sum += v; sq += v * v; }
        CHECK(Near(sum / n, 0.0, 0.01));
        CHECK(Near(std::sqrt(sq / n), 0.2, 0.01));
    }
    {   // latency of 2 steps
        ScalarSensor s(0, 0, 2, 1, 1);
        s.Sample(1); s.Sample(2);
        CHECK(Near(s.Sample(3), 1.0));
        CHECK(Near(s.Sample(4), 2.0));
    }
    {   // slow sensor holds its value
        ScalarSensor s(0, 0, 0, 3, 1);
        CHECK(Near(s.Sample(1), 1.0));
        CHECK(Near(s.Sample(2), 1.0));
        CHECK(Near(s.Sample(3), 1.0));
        CHECK(Near(s.Sample(4), 4.0));
    }
    {   // tilt from gravity, drone held still
        const Triple f = WorldToBody({ 0, 0, kG }, 0.2, 0.1, 0.7);
        CHECK(Near(AccelRoll(f), 0.2));
        CHECK(Near(AccelPitch(f), 0.1));
    }
    {   // yaw from a tilted magnetometer
        const Triple m = WorldToBody({ kMagNorth, 0, -kMagDown }, 0.2, -0.1, 1.0);
        CHECK(Near(MagYaw(m, 0.2, -0.1), 1.0));
    }
    {   // gyro bias 0.01 rad/s: alone it drifts, filtered it stays near tau * bias
        double gyroOnly = 0, filtered = 0;
        for (int i = 0; i < 15000; ++i) {  // 30 s
            gyroOnly += 0.01 * dt;
            filtered = Complementary(filtered, 0.01, 0.0, dt, 2.0);
        }
        CHECK(Near(gyroOnly, 0.3, 1e-6));
        CHECK(Near(filtered, 0.02, 1e-4));
    }
    {   // blending across +-pi takes the short way
        const double a = Complementary(3.13, 0.0, -3.13, dt, 2.0);
        CHECK(std::fabs(a) > 3.12);
    }
    {   // position estimator settles on the measurement
        AxisEstimator e;
        for (int i = 0; i < 10000; ++i) e.Update(0.0, 5.0, dt);
        CHECK(Near(e.pos, 5.0, 1e-3));
        CHECK(Near(e.vel, 0.0, 1e-3));
    }
    {   // free flight, tilted, thrust only: the accelerometer cannot see the tilt
        const double roll = 0.3;
        const Triple thrustAccel = BodyToWorld({ 0, 0, 10.0 }, roll, 0, 0);
        const Triple f = WorldToBody(thrustAccel, roll, 0, 0);  // a - g = thrust only
        CHECK(Near(AccelRoll(f), 0.0));
    }
    {   // whole chain: still, level drone at 2 m
        SensorSuite suite(1);
        Estimator est;
        est.Reset({ 0, 0, 2.0 });
        Truth t;
        t.p_W = { 0, 0, 2.0 };
        Estimate e;
        for (int i = 0; i < 5000; ++i) e = est.Update(suite.Sample(t), dt);
        CHECK(std::fabs(e.roll) < 0.05);
        CHECK(std::fabs(e.pitch) < 0.05);
        CHECK(std::fabs(e.yaw) < 0.05);
        CHECK(std::fabs(e.p_W.z - 2.3) < 0.2);  // includes the 0.3 m baro bias
    }

    {   // gyro calibration finds the bias and removes it
        SensorSuite suite(1);
        Estimator est;
        Truth still;
        est.CalibrateGyro(suite, still);
        CHECK(Near(est.GyroBias().x, 0.010, 0.001));
        CHECK(Near(est.GyroBias().y, -0.008, 0.001));
        CHECK(Near(est.GyroBias().z, 0.005, 0.001));

        double sum = 0;
        for (int i = 0; i < 1000; ++i) sum += est.Update(suite.Sample(still), dt).omega_B.x;
        CHECK(Near(sum / 1000, 0.0, 0.001));
    }

    if (failures == 0) std::printf("All SensorTests passed\n");
    return failures == 0 ? 0 : 1;
}