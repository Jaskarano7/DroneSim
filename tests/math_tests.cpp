#include <cmath>
#include <cstdio>
#include <numbers>

#include "math/Vec3.h"
#include "math/Mat3.h"
#include "math/Euler.h"
#include "math/Quat.h"
#include "math/FrameConversion.h"
#include "math/Pose.h"

static int g_failures = 0;

// If the condition is false, print where and what, and count the failure.
#define CHECK(cond)                                                        \
    do                                                                     \
    {                                                                      \
        if (!(cond))                                                       \
        {                                                                  \
            std::printf("FAIL %s:%d  %s\n", __FILE__, __LINE__, #cond);    \
            ++g_failures;                                                  \
        }                                                                  \
    } while (0)

static constexpr double kPi = std::numbers::pi;

// Never compare doubles with ==. Compare with a small tolerance.
static bool Near(double a, double b, double eps = 1e-12)
{
    return std::fabs(a - b) < eps;
}

static bool Near(const sim::Vec3& a, const sim::Vec3& b, double eps = 1e-12)
{
    return Near(a.x, b.x, eps) && Near(a.y, b.y, eps) && Near(a.z, b.z, eps);
}

static bool Near(const sim::Mat3& a, const sim::Mat3& b, double eps = 1e-12)
{
    for (int i = 0; i < 3; ++i)
    {
        for (int j = 0; j < 3; ++j)
        {
            if (!Near(a.m[i][j], b.m[i][j], eps))
            {
                return false;
            }
        }
    }
    return true;
}

static bool Near(const sim::Quat& a, const sim::Quat& b, double eps = 1e-12)
{
    return Near(a.w, b.w, eps) && Near(a.x, b.x, eps) && Near(a.y, b.y, eps) && Near(a.z, b.z, eps);
}

// q and -q are the same rotation, so accept both.
static bool SameRotation(const sim::Quat& a, const sim::Quat& b, double eps = 1e-12)
{
    const sim::Quat nb{ -b.w, -b.x, -b.y, -b.z };
    return Near(a, b, eps) || Near(a, nb, eps);
}

// Build a matrix from three ROWS (handy for writing hand-computed matrices).
static sim::Mat3 FromRows(const sim::Vec3& r0, const sim::Vec3& r1, const sim::Vec3& r2)
{
    return sim::Transpose(sim::FromColumns(r0, r1, r2));
}

// ---------------------------------------------------------------------------
// Vec3 tests
// ---------------------------------------------------------------------------

static void TestArithmetic()
{
    using sim::Vec3;

    CHECK(Near(Vec3{ 1, 2, 3 } + Vec3{ 4, 5, 6 }, Vec3{ 5, 7, 9 }));
    CHECK(Near(Vec3{ 5, 7, 9 } - Vec3{ 4, 5, 6 }, Vec3{ 1, 2, 3 }));
    CHECK(Near(-Vec3{ 1, -2, 3 }, Vec3{ -1, 2, -3 }));

    // Scalar multiplication in both argument orders must agree.
    CHECK(Near(Vec3{ 1, 2, 3 } * 2.0, Vec3{ 2, 4, 6 }));
    CHECK(Near(2.0 * Vec3{ 1, 2, 3 }, Vec3{ 2, 4, 6 }));
}

static void TestDot()
{
    using sim::Vec3;
    using sim::Dot;

    const Vec3 x{ 1, 0, 0 };
    const Vec3 y{ 0, 1, 0 };

    CHECK(Near(Dot(x, y), 0.0));                              // perpendicular
    CHECK(Near(Dot(Vec3{ 3, 4, 0 }, Vec3{ 3, 4, 0 }), 25.0)); // squared length
    CHECK(Near(Dot(Vec3{ 1, 2, 3 }, Vec3{ 4, 5, 6 }), 32.0)); // 4 + 10 + 18
}

static void TestCross()
{
    using sim::Vec3;
    using sim::Cross;
    using sim::Dot;

    const Vec3 x{ 1, 0, 0 };
    const Vec3 y{ 0, 1, 0 };
    const Vec3 z{ 0, 0, 1 };

    // Right-handed axes
    CHECK(Near(Cross(x, y), z));
    CHECK(Near(Cross(y, z), x));
    CHECK(Near(Cross(z, x), y));

    // Order matters: b x a = -(a x b)
    CHECK(Near(Cross(y, x), -z));

    // Parallel vectors give zero
    CHECK(Near(Cross(x, x), Vec3{ 0, 0, 0 }));

    // Hand-computed example
    const Vec3 a{ 1, 2, 3 };
    const Vec3 b{ 4, 5, 6 };
    const Vec3 c = Cross(a, b);
    CHECK(Near(c, Vec3{ -3, 6, -3 }));

    // Property: the result is perpendicular to both inputs
    CHECK(Near(Dot(c, a), 0.0));
    CHECK(Near(Dot(c, b), 0.0));
}

static void TestLengthAndNormalized()
{
    using sim::Vec3;
    using sim::Length;
    using sim::Normalized;

    CHECK(Near(Length(Vec3{ 3, 4, 0 }), 5.0));
    CHECK(Near(Length(Vec3{ 1, 2, 2 }), 3.0));
    CHECK(Near(Length(Vec3{ 0, 0, 0 }), 0.0));

    CHECK(Near(Normalized(Vec3{ 0, 0, 7 }), Vec3{ 0, 0, 1 }));

    // Property: a normalized non-zero vector has length 1
    CHECK(Near(Length(Normalized(Vec3{ 3, 4, 0 })), 1.0));
    CHECK(Near(Length(Normalized(Vec3{ -1, 2, -3 })), 1.0));
    CHECK(Near(Length(Normalized(Vec3{ 0.001, 0, 0 })), 1.0));

    // Chosen behaviour: the zero vector normalizes to the zero vector (no NaN)
    CHECK(Near(Normalized(Vec3{ 0, 0, 0 }), Vec3{ 0, 0, 0 }));
}

// ---------------------------------------------------------------------------
// Mat3 tests
// ---------------------------------------------------------------------------

static void TestMat3Basics()
{
    using sim::Mat3;
    using sim::Vec3;

    // Identity times a vector leaves it unchanged
    CHECK(Near(sim::Identity() * Vec3 { 1, 2, 3 }, Vec3{ 1, 2, 3 }));

    // The matrix from Lesson 1 (nose along +Y) applied to (1, 2, 0)
    const Mat3 yaw90 = FromRows(Vec3{ 0, -1, 0 }, Vec3{ 1, 0, 0 }, Vec3{ 0, 0, 1 });
    CHECK(Near(yaw90 * Vec3{ 1, 2, 0 }, Vec3{ -2, 1, 0 }));

    // FromColumns / Column / Row
    const Mat3 M = sim::FromColumns(Vec3{ 1, 2, 3 }, Vec3{ 4, 5, 6 }, Vec3{ 7, 8, 9 });
    CHECK(Near(sim::Column(M, 0), Vec3{ 1, 2, 3 }));
    CHECK(Near(sim::Column(M, 1), Vec3{ 4, 5, 6 }));
    CHECK(Near(sim::Column(M, 2), Vec3{ 7, 8, 9 }));
    CHECK(Near(sim::Row(M, 0), Vec3{ 1, 4, 7 }));
    CHECK(Near(sim::Row(M, 1), Vec3{ 2, 5, 8 }));
    CHECK(Near(sim::Row(M, 2), Vec3{ 3, 6, 9 }));
}

static void TestMat3Multiply()
{
    using sim::Mat3;
    using sim::Vec3;

    // Non-symmetric matrices, so order mistakes cannot hide.
    const Mat3 A = FromRows(Vec3{ 1, 2, 0 }, Vec3{ 0, 1, 3 }, Vec3{ 4, 0, 1 });
    const Mat3 B = FromRows(Vec3{ 2, 0, 1 }, Vec3{ 1, 1, 0 }, Vec3{ 0, 3, 1 });

    // Hand-computed products
    const Mat3 AB = FromRows(Vec3{ 4, 2, 1 }, Vec3{ 1, 10, 3 }, Vec3{ 8, 3, 5 });
    const Mat3 BA = FromRows(Vec3{ 6, 4, 1 }, Vec3{ 1, 3, 3 }, Vec3{ 4, 3, 10 });
    CHECK(Near(A * B, AB));
    CHECK(Near(B * A, BA));
    CHECK(!Near(A * B, B * A)); // order matters

    // (A*B)*v = A*(B*v): the product means "B first, then A"
    const Vec3 v{ 1, 2, 3 };
    CHECK(Near((A * B) * v, A * (B * v)));
    CHECK(Near((A * B) * v, Vec3{ 11, 30, 29 }));

    // Identity is neutral on both sides
    CHECK(Near(sim::Identity() * A, A));
    CHECK(Near(A * sim::Identity(), A));
}

static void TestMat3TransposeAndDeterminant()
{
    using sim::Mat3;
    using sim::Vec3;

    const Mat3 A = FromRows(Vec3{ 1, 2, 0 }, Vec3{ 0, 1, 3 }, Vec3{ 4, 0, 1 });
    const Mat3 AT = FromRows(Vec3{ 1, 0, 4 }, Vec3{ 2, 1, 0 }, Vec3{ 0, 3, 1 });
    CHECK(Near(sim::Transpose(A), AT));
    CHECK(Near(sim::Transpose(sim::Transpose(A)), A));

    // Determinants
    CHECK(Near(sim::Determinant(sim::Identity()), 1.0));
    CHECK(Near(sim::Determinant(A), 25.0)); // by the Lesson 1 formula
    CHECK(Near(sim::Determinant(FromRows(Vec3{ 1, 0, 0 }, Vec3{ 0, -1, 0 }, Vec3{ 0, 0, -1 })), 1.0)); // FRD <-> FLU
    CHECK(Near(sim::Determinant(FromRows(Vec3{ 1, 0, 0 }, Vec3{ 0, -1, 0 }, Vec3{ 0, 0, 1 })), -1.0)); // single flip: a mirror
    CHECK(Near(sim::Determinant(FromRows(Vec3{ 0, 1, 0 }, Vec3{ 1, 0, 0 }, Vec3{ 0, 0, -1 })), 1.0));  // NED <-> ENU
}

static void TestRotations()
{
    using sim::Mat3;
    using sim::Vec3;
    using sim::RotX;
    using sim::RotY;
    using sim::RotZ;

    const Vec3 x{ 1, 0, 0 };
    const Vec3 y{ 0, 1, 0 };

    // Exact values
    CHECK(Near(RotX(0.0), sim::Identity()));
    CHECK(Near(RotZ(kPi / 2) * x, Vec3{ 0, 1, 0 }));   // yaw left: nose from +X toward +Y
    CHECK(Near(RotZ(kPi / 2) * y, Vec3{ -1, 0, 0 }));
    CHECK(Near(RotX(kPi / 2) * y, Vec3{ 0, 0, 1 }));   // roll: left axis swings toward up

    // Task C: column 0 of RotY(90 deg) is the nose axis in world coordinates.
    // A positive turn about Y pitches the nose DOWN, so it points along -Z.
    CHECK(Near(sim::Column(RotY(kPi / 2), 0), Vec3{ 0, 0, -1 }));
    CHECK(Near(RotY(kPi / 2) * x, Vec3{ 0, 0, -1 }));

    // Task E: the order of rotations matters
    const Vec3 rollThenYaw = RotZ(kPi / 2) * (RotX(kPi / 2) * x);
    const Vec3 yawThenRoll = RotX(kPi / 2) * (RotZ(kPi / 2) * x);
    CHECK(Near(rollThenYaw, Vec3{ 0, 1, 0 }));
    CHECK(Near(yawThenRoll, Vec3{ 0, 0, 1 }));
    CHECK(!Near(rollThenYaw, yawThenRoll));

    // Composition equals sequence
    const Vec3 v{ 1, 2, 3 };
    CHECK(Near((RotZ(0.7) * RotX(-1.1)) * v, RotZ(0.7) * (RotX(-1.1) * v)));

    // Turns about the same axis add up, and a turn undone by the opposite angle gives identity
    CHECK(Near(RotZ(0.4) * RotZ(0.9), RotZ(1.3)));
    CHECK(Near(RotY(0.8) * RotY(-0.8), sim::Identity()));

    // Properties for many angles: orthonormal, determinant +1, lengths preserved
    const double angles[] = { 0.0, 0.3, 1.2, kPi / 2, kPi, -2.0 };
    const Vec3 w{ 1, -2, 3 };
    for (double a : angles)
    {
        const Mat3 rots[] = { RotX(a), RotY(a), RotZ(a) };
        for (const Mat3& R : rots)
        {
            CHECK(Near(sim::Transpose(R) * R, sim::Identity())); // R^T R = I
            CHECK(Near(sim::Determinant(R), 1.0));                // proper rotation
            CHECK(Near(sim::Length(R * w), sim::Length(w)));      // no stretching
        }
    }
}

// ---------------------------------------------------------------------------
// Euler tests
// ---------------------------------------------------------------------------

static void TestEuler()
{
    using sim::EulerZYX;
    using sim::Mat3;
    using sim::Vec3;

    // Zero angles give the identity
    CHECK(Near(sim::FromEulerZYX(EulerZYX{ 0, 0, 0 }), sim::Identity()));

    // One angle at a time equals the basic rotation
    CHECK(Near(sim::FromEulerZYX(EulerZYX{ 0.4, 0, 0 }), sim::RotX(0.4)));
    CHECK(Near(sim::FromEulerZYX(EulerZYX{ 0, 0.4, 0 }), sim::RotY(0.4)));
    CHECK(Near(sim::FromEulerZYX(EulerZYX{ 0, 0, kPi / 2 }), sim::RotZ(kPi / 2)));

    // All three: roll is applied first, then pitch, then yaw
    CHECK(Near(sim::FromEulerZYX(EulerZYX{ 0.3, -0.5, 1.2 }),
        sim::RotZ(1.2) * sim::RotY(-0.5) * sim::RotX(0.3)));

    // +pitch puts the nose down
    CHECK((sim::FromEulerZYX(EulerZYX{ 0, 0.3, 0 }) * Vec3 { 1, 0, 0 }).z < 0.0);

    // There and back (pitch away from +-90 degrees)
    const EulerZYX cases[] = { { 0.3, -0.5, 1.2 }, { -2.0, 1.0, -3.0 }, { 0.0, 0.0, kPi / 2 } };
    for (const EulerZYX& in : cases)
    {
        const EulerZYX out = sim::ToEulerZYX(sim::FromEulerZYX(in));
        CHECK(Near(out.roll, in.roll, 1e-9));
        CHECK(Near(out.pitch, in.pitch, 1e-9));
        CHECK(Near(out.yaw, in.yaw, 1e-9));
    }
}

// ---------------------------------------------------------------------------
// Quaternion tests
// ---------------------------------------------------------------------------

static void TestQuat()
{
    using sim::Quat;
    using sim::Vec3;
    const double c = std::sqrt(0.5); // cos 45 = sin 45
    const Vec3 v{ 1, 2, 3 };

    // The identity (default) leaves a vector unchanged
    CHECK(Near(sim::Rotate(Quat{}, v), v));

    // 90 degrees about Z sends x to y
    const Quat qz90{ c, 0, 0, c };
    CHECK(Near(sim::Rotate(qz90, Vec3{ 1, 0, 0 }), Vec3{ 0, 1, 0 }));

    // Axis-angle: the axis length does not matter, a zero axis gives the identity
    CHECK(Near(sim::QuatFromAxisAngle(Vec3{ 0, 0, 5 }, kPi / 2), qz90));
    CHECK(Near(sim::QuatFromAxisAngle(Vec3{ 0, 0, 0 }, 1.0), Quat{}));

    // Normalizing
    CHECK(Near(sim::Length(sim::Normalized(Quat{ 1, 2, 3, 4 })), 1.0));
    CHECK(Near(sim::Normalized(Quat{ 0, 0, 0, 0 }), Quat{}));

    const Quat a = sim::QuatFromAxisAngle(Vec3{ 1, 2, 3 }, 0.7);
    const Quat b = sim::QuatFromAxisAngle(Vec3{ -2, 0, 1 }, -1.3);

    // The conjugate undoes the rotation
    CHECK(Near(sim::Conjugate(a) * a, Quat{}));

    // a * b means b first, then a, and the order matters
    CHECK(Near(sim::Rotate(a * b, v), sim::Rotate(a, sim::Rotate(b, v))));
    CHECK(!Near(a * b, b * a));

    // Quaternion and matrix agree
    CHECK(Near(sim::Rotate(a, v), sim::ToMat3(a) * v));
    CHECK(Near(sim::ToMat3(a * b), sim::ToMat3(a) * sim::ToMat3(b)));

    // Matrix -> quaternion. The three 180 degree turns use the other three branches.
    const Quat cases[] = { a, b,
        sim::QuatFromAxisAngle(Vec3{ 1, 0, 0 }, kPi),
        sim::QuatFromAxisAngle(Vec3{ 0, 1, 0 }, kPi),
        sim::QuatFromAxisAngle(Vec3{ 0, 0, 1 }, kPi) };
    for (const Quat& q : cases)
    {
        CHECK(SameRotation(sim::QuatFromMat3(sim::ToMat3(q)), q));
    }

    // Euler angles to quaternion agrees with Euler angles to matrix
    const sim::EulerZYX e{ 0.3, -0.5, 1.2 };
    CHECK(Near(sim::ToMat3(sim::QuatFromEulerZYX(e)), sim::FromEulerZYX(e)));
}

// ---------------------------------------------------------------------------
// Frame conversion tests
// ---------------------------------------------------------------------------

static void TestFrameConversion()
{
    using sim::EulerZYX;
    using sim::Mat3;
    using sim::Quat;
    using sim::Vec3;

    // Bird from Lesson 1: 5 ahead, 2 right, 3 above. FRD (5, 2, -3) -> FLU (5, -2, 3)
    CHECK(Near(sim::FrdToFlu(Vec3{ 5, 2, -3 }), Vec3{ 5, -2, 3 }));
    CHECK(Near(sim::FluToFrd(Vec3{ 5, -2, 3 }), Vec3{ 5, 2, -3 }));

    // World: 1 north, 2 east, 3 down -> 2 east, 1 north, 3 below
    CHECK(Near(sim::NedToEnu(Vec3{ 1, 2, 3 }), Vec3{ 2, 1, -3 }));
    CHECK(Near(sim::EnuToNed(Vec3{ 2, 1, -3 }), Vec3{ 1, 2, 3 }));

    // Gravity points down: -Z for us, +Z (Down) for PX4
    CHECK(Near(sim::EnuToNed(Vec3{ 0, 0, -9.81 }), Vec3{ 0, 0, 9.81 }));

    // Level PX4 drone facing North has R_px4 = I. Ours must be Rz(90 degrees).
    CHECK(Near(sim::OrientationNedFrdToEnuFlu(sim::Identity()), sim::RotZ(kPi / 2)));

    // Angles: roll same, pitch flipped, yaw = 90 deg - ours
    const double yaws[] = { 0.3, -1.0, 2.5 };
    for (double yaw : yaws)
    {
        const Quat ours = sim::QuatFromEulerZYX(EulerZYX{ 0.2, 0.1, yaw });
        const Quat px4 = sim::OrientationEnuFluToNedFrd(ours);
        const EulerZYX e = sim::ToEulerZYX(px4);
        CHECK(Near(e.roll, 0.2, 1e-9));
        CHECK(Near(e.pitch, -0.1, 1e-9));
        CHECK(Near(e.yaw, kPi / 2 - yaw, 1e-9));

        // There and back gives the same rotation
        CHECK(SameRotation(sim::OrientationNedFrdToEnuFlu(px4), ours, 1e-9));

        // Rotate then convert must equal convert then rotate
        const Vec3 v_FLU{ 1, 2, 3 };
        CHECK(Near(sim::Rotate(px4, sim::FluToFrd(v_FLU)),
            sim::EnuToNed(sim::Rotate(ours, v_FLU)), 1e-9));
    }
}

// ---------------------------------------------------------------------------
// Pose tests
// ---------------------------------------------------------------------------

static void TestPose()
{
    using sim::Pose;
    using sim::Vec3;

    // Default pose: at the origin, no rotation
    Pose p0;
    CHECK(Near(sim::TransformPoint(p0, Vec3{ 1, 2, 3 }), Vec3{ 1, 2, 3 }));

    // Checkpoint quiz question: drone at (10,0,0), yawed 90 degrees, motor 1 m ahead -> (10,1,0)
    Pose p1;
    p1.p_W = Vec3{ 10, 0, 0 };
    p1.q_WB = sim::QuatFromAxisAngle(Vec3{ 0, 0, 1 }, kPi / 2);
    CHECK(Near(sim::TransformPoint(p1, Vec3{ 1, 0, 0 }), Vec3{ 10, 1, 0 }));

    // A free vector is rotated only (no translation)
    CHECK(Near(sim::RotateToWorld(p1, Vec3{ 3, 0, 0 }), Vec3{ 0, 3, 0 }));

    // Agrees with the matrix formula p_W = p_drone_W + R_WB * p_B
    Pose p2;
    p2.p_W = Vec3{ 1, -2, 3 };
    p2.q_WB = sim::QuatFromEulerZYX(sim::EulerZYX{ 0.3, -0.5, 1.2 });
    const Vec3 pB{ 0.225, 0.1, -0.05 };
    CHECK(Near(sim::TransformPoint(p2, pB), p2.p_W + sim::ToMat3(p2.q_WB) * pB));
}

int main()
{
    TestArithmetic();
    TestDot();
    TestCross();
    TestLengthAndNormalized();
    TestMat3Basics();
    TestMat3Multiply();
    TestMat3TransposeAndDeterminant();
    TestRotations();
    TestEuler();
    TestQuat();
    TestFrameConversion();
    TestPose();

    if (g_failures == 0)
    {
        std::printf("All tests passed\n");
        return 0;
    }
    std::printf("%d test(s) failed\n", g_failures);
    return 1;
}