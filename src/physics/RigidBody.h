#pragma once

// Rigid-body state, parameters, inputs and the equations of motion.
//
// Frames: W = world (X forward/East, Y left, Z up), B = body (X nose, Y left, Z up).
// Units: SI (m, m/s, rad/s, kg, kg*m^2, N, N*m).
// No DirectX here: physics must stay independent of rendering.
//
// Equations (all inputs are held constant during one step):
//   p_dot_W     = v_W
//   v_dot_W     = (m * g_W + R_WB * f_B) / m
//   q_dot_WB    = 0.5 * q_WB (x) (0, omega_B)
//   omega_dot_B = I^-1 * (tau_B - omega_B x (I * omega_B))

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
        Vec3 omega_B{ 0.0, 0.0, 0.0 };  // angular velocity, in body [rad/s]
    };

    // Things that do not change while the simulation runs.
    struct RigidBodyParams
    {
        double mass = 1.0;                      // [kg], must be > 0
        Vec3 gravity_W{ 0.0, 0.0, -9.81 };        // gravitational acceleration, in world [m/s^2]
        Vec3 inertia_B{ 0.02, 0.02, 0.04 };       // diagonal of the inertia tensor (Ixx, Iyy, Izz) [kg*m^2]
    };

    // What the outside world pushes with during this step. Milestone 4 (motors) fills this in.
    struct BodyInput
    {
        Vec3 force_B{ 0.0, 0.0, 0.0 };   // total non-gravity force, in BODY frame [N] (quad thrust: (0, 0, T))
        Vec3 torque_B{ 0.0, 0.0, 0.0 };  // total torque, in body frame [N*m]
    };

    // Time derivative of the state. dq is the raw quaternion derivative (not a unit quaternion).
    struct StateDerivative
    {
        Vec3 dp_W{ 0.0, 0.0, 0.0 };
        Vec3 dv_W{ 0.0, 0.0, 0.0 };
        Quat dq_WB{};                  // raw components, see QuatDerivative()
        Vec3 domega_B{ 0.0, 0.0, 0.0 };
    };

    // ---------------------------------------------------------------- translation

    // Weight vector in the world frame [N]: m * g_W
    inline Vec3 WeightForce_W(const RigidBodyParams& params)
    {
        return params.mass * params.gravity_W;
    }

    // Total force in the world frame [N]: F_W = m * g_W + R_WB * f_B
    // Gravity is already a world vector, so it is NOT rotated. The input force is fixed to the airframe, so it IS.
    inline Vec3 TotalForce_W(const RigidBodyState& state,
        const RigidBodyParams& params,
        const BodyInput& input)
    {
        const Mat3 R_WB = ToMat3(state.q_WB);
        const Vec3 f_W = R_WB * input.force_B;
        return WeightForce_W(params) + f_W;
    }

    // Newton's second law in the world frame [m/s^2]: a_W = F_W / m
    inline Vec3 LinearAcceleration_W(const RigidBodyState& state,
        const RigidBodyParams& params,
        const BodyInput& input)
    {
        assert(params.mass > 0.0);
        return TotalForce_W(state, params, input) * (1.0 / params.mass);
    }

    // ------------------------------------------------------------------- rotation

    // Angular momentum in the body frame [kg*m^2/s]: L_B = I * omega_B (I is diagonal)
    inline Vec3 AngularMomentum_B(const RigidBodyState& state, const RigidBodyParams& params)
    {
        const Vec3& I = params.inertia_B;
        const Vec3& w = state.omega_B;
        return Vec3{ I.x * w.x, I.y * w.y, I.z * w.z };
    }

    // Euler's rotation equation in the body frame [rad/s^2]:
    //   I * alpha_B = tau_B - omega_B x (I * omega_B)
    inline Vec3 AngularAcceleration_B(const RigidBodyState& state,
        const RigidBodyParams& params,
        const BodyInput& input)
    {
        const Vec3& I = params.inertia_B;
        assert(I.x > 0.0 && I.y > 0.0 && I.z > 0.0);

        const Vec3 L_B = AngularMomentum_B(state, params);
        const Vec3 gyro_B = Cross(state.omega_B, L_B);   // gyroscopic term [N*m]
        const Vec3 rhs_B = input.torque_B - gyro_B;
        return Vec3{ rhs_B.x / I.x, rhs_B.y / I.y, rhs_B.z / I.z };
    }

    // Rotational kinetic energy [J]: 0.5 * omega . (I * omega)
    inline double RotationalKineticEnergy(const RigidBodyState& state, const RigidBodyParams& params)
    {
        return 0.5 * Dot(state.omega_B, AngularMomentum_B(state, params));
    }

    // q_dot = 0.5 * q_WB (x) (0, omega_B). The result is a raw derivative: its components are
    // not a unit quaternion and must only ever be added (scaled by a time) to a quaternion.
    inline Quat QuatDerivative(const Quat& q_WB, const Vec3& omega_B)
    {
        Quat omegaQuat;               // pure quaternion (0, omega_B)
        omegaQuat.w = 0.0;
        omegaQuat.x = omega_B.x;
        omegaQuat.y = omega_B.y;
        omegaQuat.z = omega_B.z;

        const Quat product = q_WB * omegaQuat;

        Quat dq;
        dq.w = 0.5 * product.w;
        dq.x = 0.5 * product.x;
        dq.y = 0.5 * product.y;
        dq.z = 0.5 * product.z;
        return dq;
    }

    // q + dq * h, component by component (no normalisation).
    inline Quat QuatAddScaled(const Quat& q, const Quat& dq, double h)
    {
        Quat r;
        r.w = q.w + dq.w * h;
        r.x = q.x + dq.x * h;
        r.y = q.y + dq.y * h;
        r.z = q.z + dq.z * h;
        return r;
    }

    // ------------------------------------------------------------ full derivative

    inline StateDerivative ComputeDerivative(const RigidBodyState& state,
        const RigidBodyParams& params,
        const BodyInput& input)
    {
        StateDerivative d;
        d.dp_W = state.v_W;
        d.dv_W = LinearAcceleration_W(state, params, input);
        d.dq_WB = QuatDerivative(state.q_WB, state.omega_B);
        d.domega_B = AngularAcceleration_B(state, params, input);
        return d;
    }

    // state + derivative * h, with the quaternion normalised afterwards.
    inline RigidBodyState AddScaled(const RigidBodyState& s, const StateDerivative& d, double h)
    {
        RigidBodyState r;
        r.p_W = s.p_W + d.dp_W * h;
        r.v_W = s.v_W + d.dv_W * h;
        r.q_WB = Normalized(QuatAddScaled(s.q_WB, d.dq_WB, h));
        r.omega_B = s.omega_B + d.domega_B * h;
        return r;
    }

} // namespace sim