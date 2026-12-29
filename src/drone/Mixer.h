#pragma once

#include <algorithm>
#include <array>
#include <cmath>
#include <cstddef>

#include "drone/QuadMotors.h"

namespace sim {

    struct MixerCommand {
        double thrust = 0.0;              // N, along body +Z
        Vec3 torque_B{ 0.0, 0.0, 0.0 };   // N*m
    };

    struct MixerResult {
        MotorSpeeds speeds{};             // rad/s, order FL, RL, RR, FR
        std::array<double, 4> thrusts{};  // N
        bool saturated = false;           // true if the request could not be met exactly
    };

    inline MixerResult Mix(const MixerCommand& command, const QuadMotorParams& params)
    {
        const double d = params.armLength * std::sqrt(0.5);
        const double maxThrust = params.k_T * params.maxSpeed * params.maxSpeed;

        const double c = command.torque_B.x / (4.0 * d);                        // roll
        const double p = command.torque_B.y / (4.0 * d);                        // pitch
        const double e = command.torque_B.z / (4.0 * params.k_Q / params.k_T);  // yaw

        std::array<double, 4> change{
            c - p + e,   // FL
            c + p - e,   // RL
            -c + p + e,  // RR
            -c - p - e   // FR
        };

        MixerResult result;

        double lowest = *std::min_element(change.begin(), change.end());
        double highest = *std::max_element(change.begin(), change.end());

        // Torque too large for any base: shrink all changes equally
        if (highest - lowest > maxThrust) {
            const double scale = maxThrust / (highest - lowest);
            for (double& value : change) {
                value *= scale;
            }
            lowest *= scale;
            highest *= scale;
            result.saturated = true;
        }

        // Shift the base so every motor stays within 0..maxThrust
        double base = command.thrust / 4.0;
        if (base + lowest < 0.0) {
            base = -lowest;
            result.saturated = true;
        }
        if (base + highest > maxThrust) {
            base = maxThrust - highest;
            result.saturated = true;
        }

        for (std::size_t i = 0; i < change.size(); ++i) {
            result.thrusts[i] = std::clamp(base + change[i], 0.0, maxThrust);
            result.speeds[i] = std::sqrt(result.thrusts[i] / params.k_T);
        }

        return result;
    }

} // namespace sim