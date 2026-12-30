#pragma once

// Flat ground at world z = 0, felt through spring-damper contact points.
// Frames: W = world (Z up), B = body. SI units.

#include <cmath>

#include "physics/RigidBody.h"

namespace sim
{
    struct GroundParams
    {
        double halfSpan = 0.16;      // contact points at x, y = +-halfSpan [m]
        double footDepth = 0.05;     // feet this far below the centre of mass [m]
        double topHeight = 0.03;     // top points this far above it [m]
        double stiffness = 1000.0;   // per point [N/m]
        double damping = 25.0;       // per point, vertical [N per m/s]
        double slideDamping = 30.0;  // per point, horizontal [N per m/s]
        double friction = 0.8;       // friction coefficient mu [-]
    };

    struct GroundContact
    {
        BodyInput input;             // force and torque from the ground, in B
        bool touching = false;
    };

    // Centre-of-mass height when resting level on the four feet [m].
    inline double RestHeight(const GroundParams& g, double mass, double gravity = 9.81)
    {
        return g.footDepth - mass * gravity / (4.0 * g.stiffness);
    }

    inline GroundContact ComputeGroundContact(const RigidBodyState& state, const GroundParams& g)
    {
        const Mat3 R_WB = ToMat3(state.q_WB);

        // Body axes written in world coordinates (the columns of R_WB).
        const Vec3 x_W = R_WB * Vec3{ 1.0, 0.0, 0.0 };
        const Vec3 y_W = R_WB * Vec3{ 0.0, 1.0, 0.0 };
        const Vec3 z_W = R_WB * Vec3{ 0.0, 0.0, 1.0 };

        GroundContact result;
        const double h = g.halfSpan;

        for (int i = 0; i < 8; ++i)
        {
            const Vec3 r_B{ (i & 1) ? h : -h,
                            (i & 2) ? h : -h,
                            (i & 4) ? g.topHeight : -g.footDepth };

            const Vec3 point_W = state.p_W + R_WB * r_B;
            const double depth = -point_W.z;
            if (depth <= 0.0) continue;          // this point is in the air
            result.touching = true;

            // Velocity of this point = body velocity + rotation part.
            const Vec3 v_W = state.v_W + R_WB * Cross(state.omega_B, r_B);

            double normal = g.stiffness * depth - g.damping * v_W.z;
            if (normal < 0.0) normal = 0.0;      // the ground never pulls

            double fx = -g.slideDamping * v_W.x;
            double fy = -g.slideDamping * v_W.y;
            const double wanted = std::hypot(fx, fy);
            const double limit = g.friction * normal;
            if (wanted > limit)
            {
                const double scale = limit / wanted;
                fx *= scale;
                fy *= scale;
            }

            // World force -> body force (R transposed, using dot products).
            const Vec3 F_W{ fx, fy, normal };
            const Vec3 F_B{ Dot(x_W, F_W), Dot(y_W, F_W), Dot(z_W, F_W) };

            result.input.force_B = result.input.force_B + F_B;
            result.input.torque_B = result.input.torque_B + Cross(r_B, F_B);
        }
        return result;
    }

} // namespace sim