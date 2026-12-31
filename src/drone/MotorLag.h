#pragma once

#include <algorithm>
#include <cmath>
#include <cstddef>

#include "drone/QuadMotors.h"

namespace sim {

    class MotorLag {
    public:
        explicit MotorLag(double timeConstant = 0.05) : m_timeConstant(timeConstant) {}

        // Moves the actual motor speeds toward the commanded ones over dt seconds
        const MotorSpeeds& Update(const MotorSpeeds& command, double dt,
            const QuadMotorParams& params)
        {
            const double fraction =
                (m_timeConstant > 0.0) ? 1.0 - std::exp(-dt / m_timeConstant) : 1.0;

            for (std::size_t i = 0; i < m_speeds.size(); ++i) {
                const double target = std::clamp(command[i], 0.0, params.maxSpeed);
                m_speeds[i] += fraction * (target - m_speeds[i]);
            }
            return m_speeds;
        }

        void Reset(const MotorSpeeds& speeds = {}) { m_speeds = speeds; }

        void SetTimeConstant(double timeConstant) { m_timeConstant = timeConstant; }
        const MotorSpeeds& Speeds() const { return m_speeds; }

    private:
        double m_timeConstant;  // s
        MotorSpeeds m_speeds{}; // rad/s
    };

} // namespace sim