#pragma once

// Rigid-body state, parameters and inputs, plus the linear (translational)
// part of the equations of motion.
//
// Frames: W = world (X forward/East, Y left, Z up), B = body (X nose, Y left, Z up).
// Units: SI (m, m/s, rad/s, kg, N, N*m).
// No DirectX in this file: physics must stay independent of rendering.

#include <cassert>

#include "math/Mat3.h"
#include "math/Quat.h"
#include "math/Vec3.h"

namespace sim
{

    // The minimum we must remember to predict the future (13 numbers).
    struct RigidBodyState
    {
        Vec3 p_W{ 0.0, 0.0, 0.0 };      // position of the centre of mass, in world [m]
        Vec3 v_W{ 0.0, 0.0, 0.0 };      // velocity of the centre of mass, in world [m/s]
        Quat q_WB;                    // orientation, body -> world (identity by default)
        Vec3 omega_B{ 0.0, 0.0, 0.0 };  // angular velocity, in body [rad/s] (used from Lesson 2)
    };

    // Things that do not change while the simulation runs.
    struct RigidBodyParams
    {
        double mass = 1.0;                     // [kg], must be > 0
        Vec3 gravity_W{ 0.0, 0.0, -9.81 };       // gravitational acceleration, in world [m/s^2]
        // Inertia tensor is added in Lesson 2.
    };

    // What the outside world pushes with, this tick. Milestone 4 (motors) will fill this in.
    struct BodyInput
    {
        Vec3 force_B{ 0.0, 0.0, 0.0 };   // total non-gravity force, in BODY frame [N]
        // (quad thrust: (0, 0, T))
        Vec3 torque_B{ 0.0, 0.0, 0.0 };  // total torque, in body frame [N*m] (unused until Lesson 2)
    };

    // Weight vector in the world frame [N]: m * g_W
    inline Vec3 WeightForce_W(const RigidBodyParams& params)
    {
        return params.mass * params.gravity_W;
    }

    // Total force in the world frame [N]:
    //   F_W = m * g_W + R_WB * f_B
    // Gravity is already a world vector, so it is NOT rotated.
    // The input force is fixed to the airframe, so it IS rotated by R_WB.
    inline Vec3 TotalForce_W(const RigidBodyState& state,
        const RigidBodyParams& params,
        const BodyInput& input)
    {
        const Mat3 R_WB = ToMat3(state.q_WB);
        const Vec3 f_W = R_WB * input.force_B;
        return WeightForce_W(params) + f_W;
    }

    // Newton's second law in the world frame [m/s^2]:
    //   a_W = F_W / m
    inline Vec3 LinearAcceleration_W(const RigidBodyState& state,
        const RigidBodyParams& params,
        const BodyInput& input)
    {
        assert(params.mass > 0.0);
        return TotalForce_W(state, params, input) * (1.0 / params.mass);
    }

} // namespace sim