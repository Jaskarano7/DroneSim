#pragma once

#include <cmath>

#include "math/Vec3.h"
#include "math/Mat3.h"
#include "math/Euler.h"

// Unit quaternion, Hamilton convention, component order (w, x, y, z).
// q_WB represents the same rotation as R_WB. See docs/conventions.md.
// This header must NOT include anything from DirectX or the graphics module.
namespace sim
{

    struct Quat
    {
        // Default is the identity rotation (no rotation).
        double w = 1.0;
        double x = 0.0;
        double y = 0.0;
        double z = 0.0;
    };

    // Rotation by angleRad (radians) about axis, right-hand rule.
    //   w = cos(angle/2),  (x, y, z) = unit_axis * sin(angle/2)
    // The axis does not have to be unit length. A zero axis gives the identity.
    inline Quat QuatFromAxisAngle(const Vec3& axis, double angleRad)
    {
        if (Length(axis) < kNormalizeEpsilon)
        {
            return Quat{};
        }
        const Vec3 n = Normalized(axis);
        const double half = 0.5 * angleRad;
        const double s = std::sin(half);
        return Quat{ std::cos(half), n.x * s, n.y * s, n.z * s };
    }

    // (w, -x, -y, -z). For a unit quaternion this is the inverse rotation.
    inline Quat Conjugate(const Quat& q)
    {
        return Quat{ q.w, -q.x, -q.y, -q.z };
    }

    // Hamilton product a * b. The rightmost quaternion (b) is applied first.
    inline Quat operator*(const Quat& a, const Quat& b)
    {
        return Quat{
            a.w * b.w - a.x * b.x - a.y * b.y - a.z * b.z,
            a.w * b.x + a.x * b.w + a.y * b.z - a.z * b.y,
            a.w * b.y - a.x * b.z + a.y * b.w + a.z * b.x,
            a.w * b.z + a.x * b.y - a.y * b.x + a.z * b.w
        };
    }

    // sqrt(w^2 + x^2 + y^2 + z^2)
    inline double Length(const Quat& q)
    {
        return std::sqrt(q.w * q.w + q.x * q.x + q.y * q.y + q.z * q.z);
    }

    // q / |q|. If |q| is below kNormalizeEpsilon, returns the identity.
    inline Quat Normalized(const Quat& q)
    {
        const double len = Length(q);
        if (len < kNormalizeEpsilon)
        {
            return Quat{};
        }
        const double inv = 1.0 / len;
        return Quat{ q.w * inv, q.x * inv, q.y * inv, q.z * inv };
    }

    // Rotate vector v (in the body frame) by unit quaternion q: the result is in the world frame.
    //   u = (q.x, q.y, q.z)
    //   t = 2 * Cross(u, v)
    //   result = v + q.w * t + Cross(u, t)
    inline Vec3 Rotate(const Quat& q, const Vec3& v)
    {
        const Vec3 u{ q.x, q.y, q.z };
        const Vec3 t = 2.0 * Cross(u, v);
        return v + q.w * t + Cross(u, t);
    }

    // Rotation matrix R_WB for a UNIT quaternion q (column-vector convention).
    inline Mat3 ToMat3(const Quat& q)
    {
        const double xx = q.x * q.x;
        const double yy = q.y * q.y;
        const double zz = q.z * q.z;
        const double xy = q.x * q.y;
        const double xz = q.x * q.z;
        const double yz = q.y * q.z;
        const double wx = q.w * q.x;
        const double wy = q.w * q.y;
        const double wz = q.w * q.z;

        Mat3 R{};
        R.m[0][0] = 1.0 - 2.0 * (yy + zz);
        R.m[0][1] = 2.0 * (xy - wz);
        R.m[0][2] = 2.0 * (xz + wy);

        R.m[1][0] = 2.0 * (xy + wz);
        R.m[1][1] = 1.0 - 2.0 * (xx + zz);
        R.m[1][2] = 2.0 * (yz - wx);

        R.m[2][0] = 2.0 * (xz - wy);
        R.m[2][1] = 2.0 * (yz + wx);
        R.m[2][2] = 1.0 - 2.0 * (xx + yy);
        return R;
    }

    // Quaternion from a rotation matrix (trace-based, four cases so that the square
    // root is never taken of a tiny or negative number). The result is normalized.
    inline Quat QuatFromMat3(const Mat3& R)
    {
        const double r00 = R.m[0][0], r01 = R.m[0][1], r02 = R.m[0][2];
        const double r10 = R.m[1][0], r11 = R.m[1][1], r12 = R.m[1][2];
        const double r20 = R.m[2][0], r21 = R.m[2][1], r22 = R.m[2][2];

        const double trace = r00 + r11 + r22;
        Quat q;

        if (trace > 0.0)
        {
            const double S = 2.0 * std::sqrt(trace + 1.0);
            q.w = 0.25 * S;
            q.x = (r21 - r12) / S;
            q.y = (r02 - r20) / S;
            q.z = (r10 - r01) / S;
        }
        else if (r00 > r11 && r00 > r22)
        {
            const double S = 2.0 * std::sqrt(1.0 + r00 - r11 - r22);
            q.w = (r21 - r12) / S;
            q.x = 0.25 * S;
            q.y = (r01 + r10) / S;
            q.z = (r02 + r20) / S;
        }
        else if (r11 > r22)
        {
            const double S = 2.0 * std::sqrt(1.0 + r11 - r00 - r22);
            q.w = (r02 - r20) / S;
            q.x = (r01 + r10) / S;
            q.y = 0.25 * S;
            q.z = (r12 + r21) / S;
        }
        else
        {
            const double S = 2.0 * std::sqrt(1.0 + r22 - r00 - r11);
            q.w = (r10 - r01) / S;
            q.x = (r02 + r20) / S;
            q.y = (r12 + r21) / S;
            q.z = 0.25 * S;
        }
        return Normalized(q);
    }

    // R_WB = Rz(yaw) * Ry(pitch) * Rx(roll) as a quaternion: qz * qy * qx.
    inline Quat QuatFromEulerZYX(const EulerZYX& e)
    {
        const Quat qz = QuatFromAxisAngle(Vec3{ 0, 0, 1 }, e.yaw);
        const Quat qy = QuatFromAxisAngle(Vec3{ 0, 1, 0 }, e.pitch);
        const Quat qx = QuatFromAxisAngle(Vec3{ 1, 0, 0 }, e.roll);
        return qz * qy * qx;
    }

    // Euler angles of a quaternion: go through the matrix.
    inline EulerZYX ToEulerZYX(const Quat& q)
    {
        return ToEulerZYX(ToMat3(Normalized(q)));
    }

} // namespace sim