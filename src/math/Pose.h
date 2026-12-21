#pragma once

#include "math/Vec3.h"
#include "math/Quat.h"

// Pose of a rigid body: where it is and how it is turned.
// This header must NOT include anything from DirectX or the graphics module.
namespace sim
{

    struct Pose
    {
        Vec3 p_W;   // position of the body origin (centre of mass), world coordinates, metres
        Quat q_WB;  // orientation: turns body coordinates into world coordinates (identity by default)
    };

    // World position of a point fixed to the drone:  p_W = p_drone_W + R_WB * p_B
    inline Vec3 TransformPoint(const Pose& pose, const Vec3& p_B)
    {
        return pose.p_W + Rotate(pose.q_WB, p_B);
    }

    // A free vector (velocity, force, direction): rotation only, no translation.
    inline Vec3 RotateToWorld(const Pose& pose, const Vec3& v_B)
    {
        return Rotate(pose.q_WB, v_B);
    }

} // namespace sim