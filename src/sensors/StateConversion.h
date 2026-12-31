#pragma once

// Turns the estimator's output into the state the controllers use.

#include <cmath>

#include "math/Quat.h"
#include "physics/RigidBody.h"
#include "sensors/Estimator.h"

namespace sensors
{
    // ZYX Euler angles [rad] -> q_WB
    inline sim::Quat QuatFromEuler(double roll, double pitch, double yaw)
    {
        const double cr = std::cos(roll / 2), sr = std::sin(roll / 2);
        const double cp = std::cos(pitch / 2), sp = std::sin(pitch / 2);
        const double cy = std::cos(yaw / 2), sy = std::sin(yaw / 2);

        sim::Quat q;
        q.w = cr * cp * cy + sr * sp * sy;
        q.x = sr * cp * cy - cr * sp * sy;
        q.y = cr * sp * cy + sr * cp * sy;
        q.z = cr * cp * sy - sr * sp * cy;
        return q;
    }

    inline sim::RigidBodyState ToState(const Estimate& e)
    {
        sim::RigidBodyState s;
        s.p_W = sim::Vec3{ e.p_W.x, e.p_W.y, e.p_W.z };
        s.v_W = sim::Vec3{ e.v_W.x, e.v_W.y, e.v_W.z };
        s.q_WB = QuatFromEuler(e.roll, e.pitch, e.yaw);
        s.omega_B = sim::Vec3{ e.omega_B.x, e.omega_B.y, e.omega_B.z };
        return s;
    }
}