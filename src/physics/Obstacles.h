#pragma once

// Static axis-aligned boxes in the world frame, felt through the same contact
// points as the ground. Boxes should be bigger than the drone, because only
// the points are tested.

#include <cmath>
#include <vector>

#include "physics/Ground.h"

namespace sim
{
    struct Box
    {
        Vec3 lo;    // corner with the smallest x, y, z [m]
        Vec3 hi;    // corner with the largest x, y, z [m]
    };

    struct ObstacleContact
    {
        BodyInput input;       // force and torque in B
        bool hit = false;      // any point inside any box
        bool onTop = false;    // pushed upward by a top face
    };

    inline ObstacleContact ComputeObstacleContact(const RigidBodyState& state,
        const std::vector<Box>& boxes, const GroundParams& g)
    {
        const Mat3 R_WB = ToMat3(state.q_WB);
        const Vec3 x_W = R_WB * Vec3{ 1.0, 0.0, 0.0 };
        const Vec3 y_W = R_WB * Vec3{ 0.0, 1.0, 0.0 };
        const Vec3 z_W = R_WB * Vec3{ 0.0, 0.0, 1.0 };

        // Outward normals, in the same order as 'depth' below.
        const Vec3 normals[6] = {
            Vec3{ -1.0, 0.0, 0.0 }, Vec3{ 1.0, 0.0, 0.0 },
            Vec3{ 0.0, -1.0, 0.0 }, Vec3{ 0.0, 1.0, 0.0 },
            Vec3{ 0.0, 0.0, -1.0 }, Vec3{ 0.0, 0.0, 1.0 } };

        ObstacleContact result;
        const double h = g.halfSpan;

        for (int i = 0; i < 8; ++i)
        {
            const Vec3 r_B{ (i & 1) ? h : -h,
                            (i & 2) ? h : -h,
                            (i & 4) ? g.topHeight : -g.footDepth };
            const Vec3 p = state.p_W + R_WB * r_B;
            const Vec3 v = state.v_W + R_WB * Cross(state.omega_B, r_B);

            for (const Box& box : boxes)
            {
                const double depth[6] = {
                    p.x - box.lo.x, box.hi.x - p.x,
                    p.y - box.lo.y, box.hi.y - p.y,
                    p.z - box.lo.z, box.hi.z - p.z };

                // Smallest depth = nearest face. Zero or less = outside.
                int face = 0;
                for (int k = 1; k < 6; ++k)
                    if (depth[k] < depth[face]) face = k;
                if (depth[face] <= 0.0) continue;

                result.hit = true;
                if (face == 5) result.onTop = true;

                const Vec3 n = normals[face];
                const double vn = Dot(v, n);

                double normal = g.stiffness * depth[face] - g.damping * vn;
                if (normal < 0.0) normal = 0.0;

                Vec3 friction = (v - n * vn) * (-g.slideDamping);
                const double wanted = std::sqrt(Dot(friction, friction));
                const double limit = g.friction * normal;
                if (wanted > limit) friction = friction * (limit / wanted);

                const Vec3 F_W = n * normal + friction;
                const Vec3 F_B{ Dot(x_W, F_W), Dot(y_W, F_W), Dot(z_W, F_W) };

                result.input.force_B = result.input.force_B + F_B;
                result.input.torque_B = result.input.torque_B + Cross(r_B, F_B);
            }
        }
        return result;
    }

} // namespace sim