#pragma once

// Horizontal position hold. Position error -> velocity -> acceleration -> tilt.
// W frame: Z up. +pitch = nose down (forward), +roll = right side down.

#include <cmath>

#include "math/Vec3.h"

namespace sim
{
    struct PositionControllerParams
    {
        double kPos = 0.5;       // [1/s]  wanted speed per metre of error
        double kVel = 1.5;       // [1/s]  wanted acceleration per m/s of error
        double maxSpeed = 2.0;   // [m/s]
        double maxAccel = 2.5;   // [m/s^2] about 0.25 rad of tilt
    };

    struct TiltSetpoint
    {
        double roll = 0.0;       // [rad]
        double pitch = 0.0;      // [rad]
    };

    // Shorten (x, y) to at most 'limit', keeping its direction.
    inline void LimitLength(double& x, double& y, double limit)
    {
        const double length = std::hypot(x, y);
        if (length > limit)
        {
            x *= limit / length;
            y *= limit / length;
        }
    }

    inline TiltSetpoint ComputeTiltSetpoint(const Vec3& target_W, const Vec3& p_W,
        const Vec3& v_W, double yaw, const PositionControllerParams& params)
    {
        const double g = 9.81;

        double vx = params.kPos * (target_W.x - p_W.x);
        double vy = params.kPos * (target_W.y - p_W.y);
        LimitLength(vx, vy, params.maxSpeed);

        double ax = params.kVel * (vx - v_W.x);
        double ay = params.kVel * (vy - v_W.y);
        LimitLength(ax, ay, params.maxAccel);

        // World -> heading frame (rotate by -yaw).
        const double forward = std::cos(yaw) * ax + std::sin(yaw) * ay;
        const double left = -std::sin(yaw) * ax + std::cos(yaw) * ay;

        TiltSetpoint tilt;
        tilt.pitch = std::atan(forward / g);
        tilt.roll = std::atan(-left * std::cos(tilt.pitch) / g);
        return tilt;
    }

} // namespace sim