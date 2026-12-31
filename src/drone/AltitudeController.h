#pragma once

#include <algorithm>

#include "math/Quat.h"

// Altitude PID with gravity feedforward and tilt compensation.
namespace sim {

    struct AltitudeControllerParams {
        double kp = 6.0;             // [N/m]
        double ki = 1.5;             // [N/(m*s)]
        double kd = 5.0;             // [N per m/s]
        double maxIntegral = 5.0;    // [N] anti-windup limit
        double maxThrust = 24.0;     // [N]
        double gravity = 9.81;       // [m/s^2]
    };

    class AltitudeController {
    public:
        explicit AltitudeController(const AltitudeControllerParams& params = {})
            : params_(params) {}

        void SetParams(const AltitudeControllerParams& params) { params_ = params; }

        // zDes, z [m], vz [m/s, + up], mass [kg], dt [s]. Returns total thrust [N].
        double Update(double zDes, double z, double vz, const Quat& q_WB,
            double mass, double dt)
        {
            const double error = zDes - z;

            integral_ = std::clamp(integral_ + params_.ki * error * dt,
                -params_.maxIntegral, params_.maxIntegral);

            const double vertical = mass * params_.gravity
                + params_.kp * error
                - params_.kd * vz
                + integral_;

            // cos(roll) * cos(pitch): how much of body +Z points up
            const double cosTilt = 1.0 - 2.0 * (q_WB.x * q_WB.x + q_WB.y * q_WB.y);

            // never divide by less than 0.5 (60 degrees)
            return std::clamp(vertical / std::max(cosTilt, 0.5), 0.0, params_.maxThrust);
        }

        void Reset() { integral_ = 0.0; }

        double Integral() const { return integral_; }

    private:
        AltitudeControllerParams params_;
        double integral_ = 0.0;      // [N]
    };

} // namespace sim