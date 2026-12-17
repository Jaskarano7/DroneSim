#pragma once

#include <cmath>

#include "math/Mat3.h"

// Euler angles, ZYX sequence: R_WB = Rz(yaw) * Ry(pitch) * Rx(roll).
// All angles in radians. See docs/conventions.md.
// For input, display and logging only. Never store orientation as Euler angles.
namespace sim
{

    // If cos(pitch) is smaller than this, roll and yaw cannot be separated (gimbal lock).
    inline constexpr double kGimbalCosEpsilon = 1e-6;

    struct EulerZYX
    {
        double roll = 0.0; // about body X, positive = right side down
        double pitch = 0.0; // about body Y, positive = nose DOWN
        double yaw = 0.0; // about world Z, positive = counter-clockwise from above
    };

    // Build R_WB from Euler angles.
    // Reading right to left: roll first, then pitch, then yaw (about fixed world axes).
    // Reading left to right: yaw, then pitch, then roll (about the drone's moving axes).
    inline Mat3 FromEulerZYX(const EulerZYX& e)
    {
        return RotZ(e.yaw) * RotY(e.pitch) * RotX(e.roll);
    }

    // Extract Euler angles from R_WB.
    //   R[2][0] = -sin(pitch)
    //   (R[2][1], R[2][2]) = cos(pitch) * (sin(roll), cos(roll))
    //   (R[1][0], R[0][0]) = cos(pitch) * (sin(yaw),  cos(yaw))
    //
    // Pitch is computed with atan2(-R[2][0], cos(pitch)) instead of asin(-R[2][0]):
    // it is mathematically identical but stays accurate near +-90 degrees, and it
    // cannot fail on an argument like 1.0000000002 caused by rounding.
    //
    // Gimbal lock (cos(pitch) ~ 0): roll and yaw are not separable. We set
    // roll = 0 and put the whole remaining rotation into yaw. For pitch = +90
    // R[0][1] = sin(roll - yaw), R[1][1] = cos(roll - yaw); for pitch = -90
    // R[0][1] = -sin(roll + yaw), R[1][1] = cos(roll + yaw). With roll = 0 both give
    // yaw = atan2(-R[0][1], R[1][1]).
    inline EulerZYX ToEulerZYX(const Mat3& R)
    {
        EulerZYX e;

        const double cosPitch = std::hypot(R.m[2][1], R.m[2][2]); // always >= 0
        e.pitch = std::atan2(-R.m[2][0], cosPitch);               // in [-pi/2, pi/2]

        if (cosPitch > kGimbalCosEpsilon)
        {
            e.roll = std::atan2(R.m[2][1], R.m[2][2]);
            e.yaw = std::atan2(R.m[1][0], R.m[0][0]);
        }
        else
        {
            e.roll = 0.0;
            e.yaw = std::atan2(-R.m[0][1], R.m[1][1]);
        }
        return e;
    }

} // namespace sim