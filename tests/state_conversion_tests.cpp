#include <cmath>
#include <cstdio>

#include "math/Euler.h"
#include "sensors/StateConversion.h"

static int failures = 0;
#define CHECK(c) do { if (!(c)) { std::printf("FAIL line %d: %s\n", __LINE__, #c); ++failures; } } while (0)

static bool Near(double a, double b) { return std::fabs(a - b) <= 1e-9; }

int main()
{
    using sensors::QuatFromEuler;

    {   // zero angles: identity
        const auto q = QuatFromEuler(0, 0, 0);
        CHECK(Near(q.w, 1.0) && Near(q.x, 0.0) && Near(q.y, 0.0) && Near(q.z, 0.0));
    }
    {   // directions
        const sim::Vec3 nose{ 1.0, 0.0, 0.0 };
        const sim::Vec3 left{ 0.0, 1.0, 0.0 };
        CHECK((sim::ToMat3(QuatFromEuler(0.3, 0, 0)) * left).z > 0.0);   // right side down
        CHECK((sim::ToMat3(QuatFromEuler(0, 0.3, 0)) * nose).z < 0.0);   // nose down
        CHECK((sim::ToMat3(QuatFromEuler(0, 0, 0.3)) * nose).y > 0.0);   // counter-clockwise
    }
    {   // there and back, all angles together
        const double angles[3][3] = { { 0.3, 0.2, 1.0 }, { -0.4, 0.5, -2.5 }, { 0.1, -0.3, 3.0 } };
        for (const auto& a : angles)
        {
            const auto e = sim::ToEulerZYX(QuatFromEuler(a[0], a[1], a[2]));
            CHECK(Near(e.roll, a[0]));
            CHECK(Near(e.pitch, a[1]));
            CHECK(Near(e.yaw, a[2]));
        }
    }
    {   // every part of the estimate is copied to the right place
        sensors::Estimate est;
        est.roll = 0.1;
        est.p_W = { 1, 2, 3 };
        est.v_W = { 4, 5, 6 };
        est.omega_B = { 7, 8, 9 };
        const auto s = sensors::ToState(est);
        CHECK(s.p_W.x == 1 && s.p_W.y == 2 && s.p_W.z == 3);
        CHECK(s.v_W.x == 4 && s.v_W.y == 5 && s.v_W.z == 6);
        CHECK(s.omega_B.x == 7 && s.omega_B.y == 8 && s.omega_B.z == 9);
        CHECK(Near(s.q_WB.x, std::sin(0.05)));
    }

    if (failures == 0) std::printf("All StateConversionTests passed\n");
    return failures == 0 ? 0 : 1;
}