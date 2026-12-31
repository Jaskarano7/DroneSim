#pragma once

#include <algorithm>

#include "drone/AltitudeController.h"
#include "drone/AttitudeController.h"
#include "drone/PositionController.h"
#include "drone/QuadMotors.h"
#include "drone/RateController.h"
#include "physics/Ground.h"
#include "physics/RigidBody.h"

struct PilotParams
{
    double takeoffHeight = 1.0;  // [m]
    double climbRate = 0.5;      // [m/s]
    double targetSpeed = 1.0;    // [m/s]
    double tiltAngle = 0.35;     // [rad]
    double yawRate = 1.0;        // [rad/s]
};

struct SimParams
{
    SimParams()
    {
        body.mass = 1.2;                                   // made up, NOT measured
        body.inertia_B = sim::Vec3{ 0.012, 0.012, 0.022 };
    }

    sim::RigidBodyParams body;
    sim::QuadMotorParams motor;
    double motorLag = 0.05;      // [s]
    sim::RateControllerParams rate;
    sim::AttitudeControllerParams attitude;
    sim::AltitudeControllerParams altitude;
    sim::PositionControllerParams position;
    sim::GroundParams ground;
    double drag = 1.2;           // [N per m/s]
    PilotParams pilot;
};

// Calls f(group, label, value, min, max, format) for every editable value.
template <class F>
void ForEachParam(SimParams& p, F&& f)
{
    f("Body", "Mass [kg]", p.body.mass, 0.5, 3.0, "%.2f");
    f("Body", "Inertia Ixx [kg m^2]", p.body.inertia_B.x, 0.008, 0.05, "%.3f");
    f("Body", "Inertia Iyy [kg m^2]", p.body.inertia_B.y, 0.008, 0.05, "%.3f");
    f("Body", "Inertia Izz [kg m^2]", p.body.inertia_B.z, 0.012, 0.08, "%.3f");

    f("Motors", "k_T [N s^2]", p.motor.k_T, 0.5e-5, 2.0e-5, "%.2e");
    f("Motors", "k_Q [N m s^2]", p.motor.k_Q, 0.5e-7, 2.0e-7, "%.2e");
    f("Motors", "Arm [m]", p.motor.armLength, 0.1, 0.4, "%.3f");
    f("Motors", "Max speed [rad/s]", p.motor.maxSpeed, 500.0, 1500.0, "%.0f");
    f("Motors", "Lag [s]", p.motorLag, 0.0, 0.2, "%.3f");

    f("Rate control", "kp roll", p.rate.kp.x, 0.02, 0.4, "%.3f");
    f("Rate control", "kp pitch", p.rate.kp.y, 0.02, 0.4, "%.3f");
    f("Rate control", "kp yaw", p.rate.kp.z, 0.02, 0.5, "%.3f");
    f("Rate control", "Max roll torque [N m]", p.rate.maxTorque.x, 0.1, 1.5, "%.2f");
    f("Rate control", "Max pitch torque [N m]", p.rate.maxTorque.y, 0.1, 1.5, "%.2f");
    f("Rate control", "Max yaw torque [N m]", p.rate.maxTorque.z, 0.02, 0.3, "%.2f");

    f("Attitude control", "kp [1/s]", p.attitude.kp, 1.0, 10.0, "%.2f");
    f("Attitude control", "Max angle [rad]", p.attitude.maxAngle, 0.05, 0.6, "%.2f");
    f("Attitude control", "Max rate [rad/s]", p.attitude.maxRate, 0.5, 4.0, "%.2f");

    f("Altitude control", "kp [N/m]", p.altitude.kp, 1.0, 15.0, "%.2f");
    f("Altitude control", "ki [N/(m s)]", p.altitude.ki, 0.0, 5.0, "%.2f");
    f("Altitude control", "kd [N s/m]", p.altitude.kd, 1.0, 12.0, "%.2f");
    f("Altitude control", "Max integral [N]", p.altitude.maxIntegral, 0.0, 10.0, "%.1f");
    f("Altitude control", "Max thrust [N]", p.altitude.maxThrust, 5.0, 40.0, "%.1f");

    f("Position control", "kPos [1/s]", p.position.kPos, 0.1, 1.5, "%.2f");
    f("Position control", "kVel [1/s]", p.position.kVel, 0.5, 4.0, "%.2f");
    f("Position control", "Max speed [m/s]", p.position.maxSpeed, 0.5, 4.0, "%.2f");
    f("Position control", "Max accel [m/s^2]", p.position.maxAccel, 0.5, 4.0, "%.2f");

    f("Ground and drag", "Stiffness [N/m]", p.ground.stiffness, 300.0, 3000.0, "%.0f");
    f("Ground and drag", "Damping [N s/m]", p.ground.damping, 5.0, 40.0, "%.1f");
    f("Ground and drag", "Slide damping [N s/m]", p.ground.slideDamping, 5.0, 50.0, "%.1f");
    f("Ground and drag", "Friction", p.ground.friction, 0.0, 1.5, "%.2f");
    f("Ground and drag", "Air drag [N s/m]", p.drag, 0.0, 3.0, "%.2f");

    f("Pilot", "Takeoff height [m]", p.pilot.takeoffHeight, 0.3, 3.0, "%.2f");
    f("Pilot", "Climb speed [m/s]", p.pilot.climbRate, 0.1, 2.0, "%.2f");
    f("Pilot", "Target speed [m/s]", p.pilot.targetSpeed, 0.2, 3.0, "%.2f");
    f("Pilot", "Key tilt [rad]", p.pilot.tiltAngle, 0.05, 0.35, "%.2f");
    f("Pilot", "Yaw rate [rad/s]", p.pilot.yawRate, 0.2, 2.0, "%.2f");
}

inline void ClampParams(SimParams& p)
{
    ForEachParam(p, [](const char*, const char*, double& v, double lo, double hi, const char*)
        {
            v = std::clamp(v, lo, hi);
        });
}