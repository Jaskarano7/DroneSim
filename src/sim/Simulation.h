#pragma once

#include <cmath>
#include <ctime>
#include <vector>

#include "drone/AltitudeController.h"
#include "drone/AttitudeController.h"
#include "drone/Mixer.h"
#include "drone/MotorLag.h"
#include "drone/PositionController.h"
#include "drone/QuadMotors.h"
#include "drone/RateController.h"
#include "drone/WaypointMission.h"
#include "math/Pose.h"
#include "physics/Ground.h"
#include "physics/Integrator.h"
#include "physics/Obstacles.h"
#include "physics/RigidBody.h"
#include "sensors/Estimator.h"
#include "sensors/StateConversion.h"
#include "sim/FixedStepper.h"
#include "sim/FlightLogger.h"

// One-shot commands. Keys and buttons both use these.
enum class Action
{
    ToggleEstimate, ToggleDrag, TogglePositionHold,
    ToggleMission, ToggleLogging, StepTarget, Reset
};

// Controls that work while held down.
struct PilotInput
{
    bool up = false, down = false, holdHeight = false, reset = false;
    bool forward = false, back = false, left = false, right = false;
    bool yawLeft = false, yawRight = false;
};

class Simulation
{
public:
    explicit Simulation(const char* logDir);

    void Do(Action action);
    void Update(const PilotInput& in, double frameTime);
    bool CanDo(Action action) const;

    const sim::RigidBodyState& State() const { return m_state; }
    const sim::RigidBodyState& Estimated() const { return m_estimated; }
    const sim::Vec3& Target() const { return m_target_W; }
    double HeightTarget() const { return m_heightDes; }

    bool Armed() const { return m_armed; }
    bool Touching() const { return m_touching; }
    bool HitObstacle() const { return m_hitObstacle; }
    bool PositionHold() const { return m_positionHold; }
    bool FlyOnEstimate() const { return m_flyOnEstimate; }
    bool DragOn() const { return m_dragOn; }
    bool Saturated() const { return m_saturated; }
    bool Logging() { return m_logger.Active(); }

    sim::WaypointMission& Mission() { return m_mission; }
    const std::vector<sim::Box>& Boxes() const { return m_boxes; }

private:
    void Reset();
    void Step(const sim::AttitudeSetpoint& setpoint, double dt);
    sim::Vec3 SeenPosition() const { return m_flyOnEstimate ? m_estimated.p_W : m_state.p_W; }

    const char* m_logDir;

    sim::RigidBodyParams m_params;
    sim::QuadMotorParams m_motorParams;
    sim::RateControllerParams m_rateParams;
    sim::AttitudeControllerParams m_attitudeParams;
    sim::PositionControllerParams m_positionParams;
    sim::GroundParams m_ground;

    sim::AltitudeController m_altitude;
    sim::RigidBodyState m_state;
    sim::RigidBodyState m_estimated;
    sim::MotorLag m_motors{ 0.05 };          // lag time [s]
    sim::FixedStepper m_stepper;             // dt = 0.002 s
    sim::FlightLogger m_logger;              // 50 Hz
    sim::WaypointMission m_mission;
    std::vector<sim::Box> m_boxes;

    sensors::SensorSuite m_sensorSuite{ 1 };
    sensors::Estimator m_estimator;

    sim::Vec3 m_lastAccel_W{ 0.0, 0.0, 0.0 };
    sim::Vec3 m_target_W{ 0.0, 0.0, 0.0 };   // only x, y are used
    double m_heightDes = 1.0;                // [m]

    bool m_flyOnEstimate = false;
    bool m_dragOn = true;
    bool m_armed = false;
    bool m_touching = true;
    bool m_hitObstacle = false;
    bool m_positionHold = false;
    bool m_saturated = false;
};