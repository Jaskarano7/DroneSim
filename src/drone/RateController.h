#pragma once

#include <algorithm>

#include "math/Vec3.h"

// Body-rate P controller. No DirectX, no physics: rates in, torque out.
namespace sim {

    struct RateControllerParams {
        Vec3 kp{ 0.12, 0.12, 0.22 };        // [N*m per rad/s] roll, pitch, yaw
        Vec3 maxTorque{ 0.5, 0.5, 0.08 };   // [N*m] largest torque we ask for
    };

    // omegaDes_B: wanted body rates [rad/s]
    // omega_B:    actual body rates [rad/s]
    // returns:    torque command in the body frame [N*m]
    inline Vec3 ComputeRateTorque(const Vec3& omegaDes_B, const Vec3& omega_B,
        const RateControllerParams& params)
    {
        const Vec3 error = omegaDes_B - omega_B;

        return Vec3{
            std::clamp(params.kp.x * error.x, -params.maxTorque.x, params.maxTorque.x),
            std::clamp(params.kp.y * error.y, -params.maxTorque.y, params.maxTorque.y),
            std::clamp(params.kp.z * error.z, -params.maxTorque.z, params.maxTorque.z)
        };
    }

} // namespace sim