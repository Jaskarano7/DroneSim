#pragma once

#include <cmath>

// Core math types. SI units, double precision.
// This header must NOT include anything from DirectX or the graphics module.
namespace sim
{

    // Vectors shorter than this are treated as "zero length" by Normalized().
    inline constexpr double kNormalizeEpsilon = 1e-12;

    struct Vec3
    {
        double x = 0.0;
        double y = 0.0;
        double z = 0.0;
    };

    // a + b
    inline Vec3 operator+(const Vec3& a, const Vec3& b)
    {
        return Vec3{ a.x + b.x, a.y + b.y, a.z + b.z };
    }

    // a - b
    inline Vec3 operator-(const Vec3& a, const Vec3& b)
    {
        return Vec3{ a.x - b.x, a.y - b.y, a.z - b.z };
    }

    // -a
    inline Vec3 operator-(const Vec3& a)
    {
        return Vec3{ -a.x, -a.y, -a.z };
    }

    // a * s  (vector times scalar)
    inline Vec3 operator*(const Vec3& a, double s)
    {
        return Vec3{ a.x * s, a.y * s, a.z * s };
    }

    // s * a  (scalar times vector): reuses the other overload, so the arithmetic lives in one place
    inline Vec3 operator*(double s, const Vec3& a)
    {
        return a * s;
    }

    // a . b
    inline double Dot(const Vec3& a, const Vec3& b)
    {
        return a.x * b.x + a.y * b.y + a.z * b.z;
    }

    // a x b  (right-handed)
    inline Vec3 Cross(const Vec3& a, const Vec3& b)
    {
        return Vec3{
            a.y * b.z - a.z * b.y,
            a.z * b.x - a.x * b.z,
            a.x * b.y - a.y * b.x
        };
    }

    // |a|
    inline double Length(const Vec3& a)
    {
        return std::sqrt(Dot(a, a));
    }

    // a / |a|. Returns the zero vector if |a| is below kNormalizeEpsilon.
    inline Vec3 Normalized(const Vec3& a)
    {
        const double len = Length(a);
        if (len < kNormalizeEpsilon)
        {
            return Vec3{};
        }
        return a * (1.0 / len);
    }

} // namespace sim