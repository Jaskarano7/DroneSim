#pragma once

#include <algorithm>
#include <array>
#include <cmath>
#include <cstddef>

#include "physics/RigidBody.h"

namespace sim {

    // Motor order everywhere: FL, RL, RR, FR
    using MotorSpeeds = std::array<double, 4>;  // rad/s

    // Illustrative teaching values, not measured from real hardware
    struct QuadMotorParams {
        double k_T = 1.0e-5;      // N*s^2
        double k_Q = 1.0e-7;      // N*m*s^2
        double armLength = 0.225; // m
        double maxSpeed = 1000.0; // rad/s
    };

    inline double MotorThrust(double speed, const QuadMotorParams& params)
    {
        const double w = std::clamp(speed, 0.0, params.maxSpeed);
        return params.k_T * w * w;
    }

    inline double MotorReactionTorque(double speed, const QuadMotorParams& params)
    {
        const double w = std::clamp(speed, 0.0, params.maxSpeed);
        return params.k_Q * w * w;
    }

    inline BodyInput ComputeMotorInput(const MotorSpeeds& speeds, const QuadMotorParams& params)
    {
        // x and y distance of each motor from the centre of mass (arms at 45 degrees)
        const double d = params.armLength * std::sqrt(0.5);

        const std::array<double, 4> x_B{ d, -d, -d, d };
        const std::array<double, 4> y_B{ d, d, -d, -d };
        // Reaction torque sign: CW propeller = +1, CCW propeller = -1
        const std::array<double, 4> yawSign{ 1.0, -1.0, 1.0, -1.0 };

        double totalThrust = 0.0;
        double tau_x = 0.0;
        double tau_y = 0.0;
        double tau_z = 0.0;

        for (std::size_t i = 0; i < speeds.size(); ++i) {
            const double thrust = MotorThrust(speeds[i], params);
            totalThrust += thrust;
            tau_x += y_B[i] * thrust;
            tau_y += -x_B[i] * thrust;
            tau_z += yawSign[i] * MotorReactionTorque(speeds[i], params);
        }

        BodyInput input;
        input.force_B = Vec3{ 0.0, 0.0, totalThrust };
        input.torque_B = Vec3{ tau_x, tau_y, tau_z };
        return input;
    }

} // namespace sim