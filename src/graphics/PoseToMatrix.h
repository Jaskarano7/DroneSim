#pragma once

#include <DirectXMath.h>

#include "math/Pose.h"
#include "math/Mat3.h"
#include "math/Quat.h"

// The ONE place where our column-vector pose (R_WB, p_W) becomes DirectXMath's
// row-vector matrix (v' = v * M). See "Math library notes" in docs/conventions.md.
//
//   row 0 of M = column 0 of R_WB  (body X axis in world coordinates)
//   row 1 of M = column 1 of R_WB  (body Y axis)
//   row 2 of M = column 2 of R_WB  (body Z axis)
//   row 3 of M = position p_W
//
// Double precision in the core, float for the GPU: the cast happens here.
inline DirectX::XMMATRIX PoseToXMMatrix(const sim::Pose& pose)
{
    const sim::Mat3 R = sim::ToMat3(sim::Normalized(pose.q_WB));
    const sim::Vec3& p = pose.p_W;

    const DirectX::XMFLOAT4X4 f(
        static_cast<float>(R.m[0][0]), static_cast<float>(R.m[1][0]), static_cast<float>(R.m[2][0]), 0.0f,
        static_cast<float>(R.m[0][1]), static_cast<float>(R.m[1][1]), static_cast<float>(R.m[2][1]), 0.0f,
        static_cast<float>(R.m[0][2]), static_cast<float>(R.m[1][2]), static_cast<float>(R.m[2][2]), 0.0f,
        static_cast<float>(p.x), static_cast<float>(p.y), static_cast<float>(p.z), 1.0f);

    return DirectX::XMLoadFloat4x4(&f);
}