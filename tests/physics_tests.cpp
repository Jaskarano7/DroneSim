// Tests for src/physics/RigidBody.h (Milestone 3, Code A).
// Every expected number below is either a hand calculation from Lesson 1
// or a closed-form formula that does not use the matrix code.

#include <cmath>
#include <cstdio>

#include "math/Quat.h"
#include "math/Vec3.h"
#include "physics/RigidBody.h"

using namespace sim;

static int g_failures = 0;

#define CHECK(cond)                                                              \
    do {                                                                         \
        if (!(cond)) {                                                           \
            std::printf("FAIL %s:%d  %s\n", __FILE__, __LINE__, #cond);          \
            ++g_failures;                                                        \
        }                                                                        \
    } while (0)

static constexpr double kPi = 3.14159265358979323846;
static double Deg(double d) { return d * kPi / 180.0; }

static bool Near(double a, double b, double eps = 1e-9) { return std::fabs(a - b) <= eps; }

static bool Near(const Vec3& a, const Vec3& b, double eps = 1e-9)
{
    return Near(a.x, b.x, eps) && Near(a.y, b.y, eps) && Near(a.z, b.z, eps);
}

// Quaternion for a rotation of `angleRad` about world axis `axis` (right-hand rule).
static Quat AxisAngle(const Vec3& axis, double angleRad)
{
    return QuatFromAxisAngle(axis, angleRad);
}

static const Vec3 kX{ 1.0, 0.0, 0.0 };
static const Vec3 kY{ 0.0, 1.0, 0.0 };
static const Vec3 kZ{ 0.0, 0.0, 1.0 };

// Motors off: only gravity acts. a = (0, 0, -9.81), whatever the mass.
static void TestFreeFall()
{
    RigidBodyState s;
    RigidBodyParams p;
    BodyInput in; // zero force

    p.mass = 2.0;
    CHECK(Near(LinearAcceleration_W(s, p, in), Vec3{ 0.0, 0.0, -9.81 }));

    p.mass = 0.1; // heavier or lighter, same fall
    CHECK(Near(LinearAcceleration_W(s, p, in), Vec3{ 0.0, 0.0, -9.81 }));

    // Orientation does not matter when there is no thrust.
    s.q_WB = AxisAngle(kY, Deg(40.0));
    CHECK(Near(LinearAcceleration_W(s, p, in), Vec3{ 0.0, 0.0, -9.81 }));
}

// Level drone, T = m*g -> zero acceleration (hover thrust).
static void TestHoverThrust()
{
    RigidBodyState s;
    RigidBodyParams p;
    BodyInput in;

    p.mass = 2.0;
    in.force_B = Vec3{ 0.0, 0.0, p.mass * 9.81 };
    CHECK(Near(LinearAcceleration_W(s, p, in), Vec3{ 0.0, 0.0, 0.0 }));

    // Hover thrust holds for any velocity: velocity does not change the force.
    s.v_W = Vec3{ 0.0, 0.0, 2.0 };
    CHECK(Near(LinearAcceleration_W(s, p, in), Vec3{ 0.0, 0.0, 0.0 }));
}

// Lesson 1, Example 1: m = 1.5, T = 18 N level -> a = (0, 0, 2.19).
static void TestLevelThrustAboveWeight()
{
    RigidBodyState s;
    RigidBodyParams p;
    BodyInput in;
    p.mass = 1.5;
    in.force_B = Vec3{ 0.0, 0.0, 18.0 };

    const Vec3 a = LinearAcceleration_W(s, p, in);
    CHECK(Near(a, Vec3{ 0.0, 0.0, (18.0 - 1.5 * 9.81) / 1.5 }));
    CHECK(Near(a, Vec3{ 0.0, 0.0, 2.19 }, 1e-9));
}

// Lesson 1, Example 2: pitch +10 deg (nose down) -> a = (2.084, 0, 2.008).
static void TestPitchedThrust()
{
    RigidBodyState s;
    RigidBodyParams p;
    BodyInput in;
    p.mass = 1.5;
    in.force_B = Vec3{ 0.0, 0.0, 18.0 };
    s.q_WB = AxisAngle(kY, Deg(10.0)); // positive pitch = rotation about +Y

    const Vec3 a = LinearAcceleration_W(s, p, in);
    CHECK(Near(a.x, 18.0 * std::sin(Deg(10.0)) / 1.5));
    CHECK(Near(a.y, 0.0));
    CHECK(Near(a.z, (18.0 * std::cos(Deg(10.0)) - 1.5 * 9.81) / 1.5));
    CHECK(Near(a, Vec3{ 2.084, 0.0, 2.008 }, 1e-3)); // the numbers from the lesson
    CHECK(a.x > 0.0); // nose down -> accelerates FORWARD
}

// Lesson 1 task: roll +30 deg (right side down), m = 1, T = 12 -> a = (0, -6, 0.582).
static void TestRolledThrust()
{
    RigidBodyState s;
    RigidBodyParams p;
    BodyInput in;
    p.mass = 1.0;
    in.force_B = Vec3{ 0.0, 0.0, 12.0 };
    s.q_WB = AxisAngle(kX, Deg(30.0)); // positive roll = rotation about +X

    const Vec3 a = LinearAcceleration_W(s, p, in);
    CHECK(Near(a, Vec3{ 0.0, -6.0, 12.0 * std::cos(Deg(30.0)) - 9.81 }));
    CHECK(Near(a, Vec3{ 0.0, -6.0, 0.582 }, 1e-3));
    CHECK(a.y < 0.0); // right side down -> accelerates to the RIGHT (-Y)
}

// Roll 30 deg and hold height: T = m*g / cos(30), a = (0, -g*tan(30), 0).
static void TestHoldAltitudeWhileTilted()
{
    RigidBodyState s;
    RigidBodyParams p;
    BodyInput in;
    p.mass = 1.0;
    s.q_WB = AxisAngle(kX, Deg(30.0));

    const double T = p.mass * 9.81 / std::cos(Deg(30.0)); // about 11.33 N
    in.force_B = Vec3{ 0.0, 0.0, T };

    const Vec3 a = LinearAcceleration_W(s, p, in);
    CHECK(Near(T, 11.3280, 1e-3));
    CHECK(Near(a.x, 0.0));
    CHECK(Near(a.y, -9.81 * std::tan(Deg(30.0))));
    CHECK(Near(a.z, 0.0));
}

// Yaw only spins the drone about the vertical; a level drone's thrust still points up.
static void TestYawDoesNotChangeLevelThrust()
{
    RigidBodyState s;
    RigidBodyParams p;
    BodyInput in;
    p.mass = 1.5;
    in.force_B = Vec3{ 0.0, 0.0, 18.0 };
    s.q_WB = AxisAngle(kZ, Deg(90.0));

    CHECK(Near(LinearAcceleration_W(s, p, in), Vec3{ 0.0, 0.0, 2.19 }));
}

// Composition order: yaw 90 deg first in the world, then pitch 10 deg about the body Y.
// R_WB = Rz(yaw) * Ry(pitch): the nose-down tilt pushes along the drone's own forward,
// which yaw 90 deg has turned from +X (world) to +Y (world).
static void TestYawThenPitch()
{
    RigidBodyState s;
    RigidBodyParams p;
    BodyInput in;
    p.mass = 1.5;
    in.force_B = Vec3{ 0.0, 0.0, 18.0 };
    s.q_WB = AxisAngle(kZ, Deg(90.0)) * AxisAngle(kY, Deg(10.0)); // rightmost applies first

    const Vec3 a = LinearAcceleration_W(s, p, in);
    CHECK(Near(a.x, 0.0));
    CHECK(Near(a.y, 18.0 * std::sin(Deg(10.0)) / 1.5));
    CHECK(Near(a.z, (18.0 * std::cos(Deg(10.0)) - 1.5 * 9.81) / 1.5));
}

// Tilting turns the thrust but never changes its size.
static void TestThrustLengthIsPreserved()
{
    RigidBodyState s;
    RigidBodyParams p;
    p.gravity_W = Vec3{ 0.0, 0.0, 0.0 }; // switch gravity off to isolate the thrust
    p.mass = 1.0;
    BodyInput in;
    in.force_B = Vec3{ 0.0, 0.0, 10.0 };

    s.q_WB = Normalized(AxisAngle(kZ, Deg(33.0)) * AxisAngle(kY, Deg(60.0)) * AxisAngle(kX, Deg(-25.0)));
    const Vec3 a = LinearAcceleration_W(s, p, in);
    CHECK(Near(Length(a), 10.0));

    // 60 deg pitch, T = 10: Lesson example (8.66, 0, 5).
    s.q_WB = AxisAngle(kY, Deg(60.0));
    CHECK(Near(LinearAcceleration_W(s, p, in), Vec3{ 8.66025403784, 0.0, 5.0 }, 1e-9));
}

// Same force on a heavier body gives a smaller acceleration (a = F/m, but gravity cancels).
static void TestMassScaling()
{
    RigidBodyState s;
    RigidBodyParams p;
    BodyInput in;
    p.gravity_W = Vec3{ 0.0, 0.0, 0.0 };
    in.force_B = Vec3{ 0.0, 0.0, 12.0 };

    p.mass = 1.0;
    CHECK(Near(LinearAcceleration_W(s, p, in), Vec3{ 0.0, 0.0, 12.0 }));
    p.mass = 4.0;
    CHECK(Near(LinearAcceleration_W(s, p, in), Vec3{ 0.0, 0.0, 3.0 }));
}

int main()
{
    TestFreeFall();
    TestHoverThrust();
    TestLevelThrustAboveWeight();
    TestPitchedThrust();
    TestRolledThrust();
    TestHoldAltitudeWhileTilted();
    TestYawDoesNotChangeLevelThrust();
    TestYawThenPitch();
    TestThrustLengthIsPreserved();
    TestMassScaling();

    if (g_failures == 0)
    {
        std::printf("All physics tests passed\n");
        return 0;
    }
    std::printf("%d check(s) failed\n", g_failures);
    return 1;
}