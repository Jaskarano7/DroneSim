#include <cmath>
#include <cstdio>

#include "math/Vec3.h"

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

// Never compare doubles with ==. Compare with a small tolerance.
static bool Near(double a, double b, double eps = 1e-12)
{
    return std::fabs(a - b) < eps;
}

static bool Near(const sim::Vec3& a, const sim::Vec3& b, double eps = 1e-12)
{
    return Near(a.x, b.x, eps) && Near(a.y, b.y, eps) && Near(a.z, b.z, eps);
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

int main()
{
    TestArithmetic();
    TestDot();
    TestCross();
    TestLengthAndNormalized();

    if (g_failures == 0)
    {
        std::printf("All tests passed\n");
        return 0;
    }
    std::printf("%d test(s) failed\n", g_failures);
    return 1;
}