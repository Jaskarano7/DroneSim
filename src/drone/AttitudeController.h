#pragma once

#include <algorithm>

#include "math/Quat.h"

// Outer loop: wanted roll/pitch angle -> wanted body rate. For small tilts only.
namespace sim {

    struct AttitudeControllerParams {
        double kp = 4.0;          // [1/s]
        double maxAngle = 0.35;   // [rad] largest roll or pitch we allow
        double maxRate = 2.0;     // [rad/s] largest roll or pitch rate we ask for
    };

    struct AttitudeSetpoint {
        double roll = 0.0;        // [rad]   + right side down
        double pitch = 0.0;       // [rad]   + nose down
        double yawRate = 0.0;     // [rad/s] + counter-clockwise
    };

    // Returns the wanted body rates [rad/s] for the rate controller.
    inline Vec3 ComputeRateSetpoint(const AttitudeSetpoint& setpoint, const Quat& q_WB,
        const AttitudeControllerParams& params)
    {
        const EulerZYX angle = ToEulerZYX(q_WB);

        const double rollDes = std::clamp(setpoint.roll, -params.maxAngle, params.maxAngle);
        const double pitchDes = std::clamp(setpoint.pitch, -params.maxAngle, params.maxAngle);

        return Vec3{
            std::clamp(params.kp * (rollDes - angle.roll), -params.maxRate, params.maxRate),
            std::clamp(params.kp * (pitchDes - angle.pitch), -params.maxRate, params.maxRate),
            setpoint.yawRate
        };
    }

} // namespace sim