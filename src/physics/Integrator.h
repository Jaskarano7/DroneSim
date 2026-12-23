#pragma once

// Time integrators for the rigid body. All of them hold the input (force, torque) constant
// during one step, and all of them leave the orientation as a unit quaternion.

#include "physics/RigidBody.h"

namespace sim
{

    enum class IntegratorType
    {
        ExplicitEuler,      // every quantity uses the OLD rates
        SemiImplicitEuler,  // update velocities first, then positions/orientation use the NEW velocities
        RK4                 // classical 4th-order Runge-Kutta
    };

    inline RigidBodyState StepExplicitEuler(const RigidBodyState& s,
        const RigidBodyParams& p,
        const BodyInput& in,
        double dt)
    {
        const StateDerivative k1 = ComputeDerivative(s, p, in);
        return AddScaled(s, k1, dt);
    }

    inline RigidBodyState StepSemiImplicitEuler(const RigidBodyState& s,
        const RigidBodyParams& p,
        const BodyInput& in,
        double dt)
    {
        const Vec3 a_W = LinearAcceleration_W(s, p, in);
        const Vec3 alpha_B = AngularAcceleration_B(s, p, in);

        RigidBodyState r = s;
        r.v_W = s.v_W + a_W * dt;                 // velocities first...
        r.omega_B = s.omega_B + alpha_B * dt;
        r.p_W = s.p_W + r.v_W * dt;               // ...then positions use the NEW velocities
        r.q_WB = Normalized(QuatAddScaled(s.q_WB, QuatDerivative(s.q_WB, r.omega_B), dt));
        return r;
    }

    inline RigidBodyState StepRK4(const RigidBodyState& s,
        const RigidBodyParams& p,
        const BodyInput& in,
        double dt)
    {
        const StateDerivative k1 = ComputeDerivative(s, p, in);
        const StateDerivative k2 = ComputeDerivative(AddScaled(s, k1, 0.5 * dt), p, in);
        const StateDerivative k3 = ComputeDerivative(AddScaled(s, k2, 0.5 * dt), p, in);
        const StateDerivative k4 = ComputeDerivative(AddScaled(s, k3, dt), p, in);

        const double w = dt / 6.0;

        RigidBodyState r;
        r.p_W = s.p_W + (k1.dp_W + 2.0 * k2.dp_W + 2.0 * k3.dp_W + k4.dp_W) * w;
        r.v_W = s.v_W + (k1.dv_W + 2.0 * k2.dv_W + 2.0 * k3.dv_W + k4.dv_W) * w;
        r.omega_B = s.omega_B + (k1.domega_B + 2.0 * k2.domega_B + 2.0 * k3.domega_B + k4.domega_B) * w;

        Quat q = s.q_WB;
        q.w += (k1.dq_WB.w + 2.0 * k2.dq_WB.w + 2.0 * k3.dq_WB.w + k4.dq_WB.w) * w;
        q.x += (k1.dq_WB.x + 2.0 * k2.dq_WB.x + 2.0 * k3.dq_WB.x + k4.dq_WB.x) * w;
        q.y += (k1.dq_WB.y + 2.0 * k2.dq_WB.y + 2.0 * k3.dq_WB.y + k4.dq_WB.y) * w;
        q.z += (k1.dq_WB.z + 2.0 * k2.dq_WB.z + 2.0 * k3.dq_WB.z + k4.dq_WB.z) * w;
        r.q_WB = Normalized(q);
        return r;
    }

    // One simulation step of length dt [s].
    inline RigidBodyState Step(const RigidBodyState& s,
        const RigidBodyParams& p,
        const BodyInput& in,
        double dt,
        IntegratorType type)
    {
        switch (type)
        {
        case IntegratorType::ExplicitEuler:     return StepExplicitEuler(s, p, in, dt);
        case IntegratorType::SemiImplicitEuler: return StepSemiImplicitEuler(s, p, in, dt);
        case IntegratorType::RK4:               return StepRK4(s, p, in, dt);
        }
        return s;
    }

} // namespace sim