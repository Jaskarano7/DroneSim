#include "sim/Simulation.h"
#include <limits>

namespace
{
    const sim::MotorSpeeds kMotorsOff{ 0.0, 0.0, 0.0, 0.0 };

    sensors::Truth MakeTruth(const sim::RigidBodyState& s, const sim::Vec3& a_W)
    {
        const sim::EulerZYX e = sim::ToEulerZYX(s.q_WB);
        sensors::Truth t;
        t.roll = e.roll;
        t.pitch = e.pitch;
        t.yaw = e.yaw;
        t.omega_B = { s.omega_B.x, s.omega_B.y, s.omega_B.z };
        t.a_W = { a_W.x, a_W.y, a_W.z };
        t.p_W = { s.p_W.x, s.p_W.y, s.p_W.z };
        return t;
    }

    sim::LogState ToLogState(const sim::RigidBodyState& s)
    {
        const sim::EulerZYX e = sim::ToEulerZYX(s.q_WB);
        return { s.p_W.x, s.p_W.y, s.p_W.z, s.v_W.x, s.v_W.y, s.v_W.z, e.roll, e.pitch, e.yaw };
    }
}

Simulation::Simulation(const char* logDir)
    : m_logDir(logDir),
    m_mission(DefaultScene().waypoints),
    m_scene(DefaultScene())
{
    ApplyParams();
    Reset();
}

void Simulation::SetScene(const Scene& scene)
{
    if (m_armed) return;

    m_scene = scene;
    SanitizeScene(m_scene);
    m_mission = sim::WaypointMission(m_scene.waypoints);

    // A box was put on the drone: move the drone back to the start.
    if (InsideAnyBox(m_scene, m_state.p_W, m_p.ground.halfSpan)) Reset();
}

void Simulation::ApplyParams()
{
    ClampParams(m_p);
    m_altitude.SetParams(m_p.altitude);
    m_motors.SetTimeConstant(m_p.motorLag);
}

// Back to standing on the ground. Switches and parameters are kept.
void Simulation::Reset()
{
    m_logger.Stop();                       // a reset would be a jump in the data

    m_history.Clear();
    m_time = 0.0;
    m_nextSample = 0.0;

    m_state = sim::RigidBodyState{};
    m_state.p_W = sim::Vec3{ 0.0, 0.0, sim::RestHeight(m_p.ground, m_p.body.mass) };
    m_motors.Reset(kMotorsOff);
    m_altitude.Reset();
    m_armed = false;
    m_touching = true;
    m_hitObstacle = false;
    m_positionHold = false;
    m_mission.Stop();
    m_target_W = m_state.p_W;
    m_heightDes = m_p.pilot.takeoffHeight;

    // Standing still: set the estimator and measure the sensor biases.
    m_sensorSuite = sensors::SensorSuite(1);
    const sensors::Truth still = MakeTruth(m_state, sim::Vec3{ 0.0, 0.0, 0.0 });
    m_estimator.Reset({ m_state.p_W.x, m_state.p_W.y, m_state.p_W.z });
    m_estimator.CalibrateGyro(m_sensorSuite, still);
    m_estimator.CalibrateAccel(m_sensorSuite, still);
    m_estimator.CalibrateBaro(m_sensorSuite, still, m_state.p_W.z);
    m_estimated = m_state;
    m_lastAccel_W = sim::Vec3{ 0.0, 0.0, 0.0 };
}

bool Simulation::CanDo(Action action) const
{
    const bool flying = m_armed && !m_touching;
    switch (action)
    {
    case Action::ToggleMission:
    return m_mission.Active() || (flying && !m_scene.waypoints.empty());
    case Action::StepTarget:
        return flying && m_positionHold && !m_mission.Active();
    default:
        return true;
    }
}

void Simulation::Do(Action action)
{
    if (!CanDo(action)) return;

    switch (action)
    {
    case Action::ToggleEstimate:
        m_flyOnEstimate = !m_flyOnEstimate;
        m_target_W = SeenPosition();
        break;
    case Action::ToggleDrag:
        m_dragOn = !m_dragOn;
        break;
    case Action::TogglePositionHold:
        m_positionHold = !m_positionHold;
        m_mission.Stop();
        m_target_W = SeenPosition();
        break;
    case Action::ToggleMission:
        if (m_mission.Active())
        {
            m_mission.Stop();              // hold where we are now
            m_target_W = SeenPosition();
        }
        else
        {
            m_mission.Start();
            m_positionHold = true;
        }
        break;
    case Action::ToggleLogging:
        if (m_logger.Active()) m_logger.Stop();
        else m_logger.Start(sim::MakeLogPath(m_logDir, std::time(nullptr)));
        break;
    case Action::StepTarget:
        m_target_W.x += 1.0;
        break;
    case Action::Reset:
        Reset();
        break;
    }
}

void Simulation::Update(const PilotInput& in, double frameTime)
{
    const PilotParams& pilot = m_p.pilot;

    // ---- arm / disarm ----
    if (!m_armed && in.up)
    {
        m_armed = true;
        m_altitude.Reset();
        m_heightDes = pilot.takeoffHeight;
    }
    if (m_armed && m_touching && in.down) m_armed = false;
    if (!m_armed) m_mission.Stop();

    // ---- wanted height ----
    if (in.up)   m_heightDes += pilot.climbRate * frameTime;
    if (in.down) m_heightDes -= pilot.climbRate * frameTime;
    if (in.holdHeight) m_heightDes = SeenPosition().z;
    if (m_heightDes < 0.0) m_heightDes = 0.0;

    if (in.reset) Reset();

    // ---- wanted angles and yaw rate ----
    sim::AttitudeSetpoint setpoint;        // zero: level, not turning
    if (in.yawLeft)  setpoint.yawRate += pilot.yawRate;
    if (in.yawRight) setpoint.yawRate -= pilot.yawRate;

    if (!m_positionHold)
    {
        if (in.right)   setpoint.roll += pilot.tiltAngle;
        if (in.left)    setpoint.roll -= pilot.tiltAngle;
        if (in.forward) setpoint.pitch += pilot.tiltAngle;
        if (in.back)    setpoint.pitch -= pilot.tiltAngle;
    }
    else if (!m_armed || m_touching)
    {
        m_target_W = SeenPosition();
    }
    else if (!m_mission.Active())
    {
        // Move the target relative to the drone's heading.
        const double yaw = sim::ToEulerZYX(m_flyOnEstimate ? m_estimated.q_WB : m_state.q_WB).yaw;
        const double move = pilot.targetSpeed * frameTime;
        double forward = 0.0, left = 0.0;
        if (in.forward) forward += move;
        if (in.back)    forward -= move;
        if (in.left)    left += move;
        if (in.right)   left -= move;
        m_target_W.x += std::cos(yaw) * forward - std::sin(yaw) * left;
        m_target_W.y += std::sin(yaw) * forward + std::cos(yaw) * left;
    }

    m_stepper.Advance(frameTime, [&](double dt) { Step(setpoint, dt); });
}

// One fixed step: sensors -> estimator -> controllers -> mixer -> motors -> physics.
void Simulation::Step(const sim::AttitudeSetpoint& setpoint, double dt)
{
    const sensors::Readings readings = m_sensorSuite.Sample(MakeTruth(m_state, m_lastAccel_W));
    m_estimated = ToState(m_estimator.Update(readings, dt));

    if (m_logger.Active())
    {
        sim::LogSample sample;
        sample.truth = ToLogState(m_state);
        sample.est = ToLogState(m_estimated);
        sample.targetX = m_target_W.x;
        sample.targetY = m_target_W.y;
        sample.targetZ = m_heightDes;
        sample.flyOnEstimate = m_flyOnEstimate;
        sample.drag = m_dragOn;
        sample.hit = m_hitObstacle;
        m_logger.Log(sample, dt);
    }

    // The controllers see only this.
    const sim::RigidBodyState& seen = m_flyOnEstimate ? m_estimated : m_state;

    sim::MotorSpeeds commanded = kMotorsOff;
    m_saturated = false;

    if (m_armed)
    {
        if (m_mission.Active() && !m_touching)
        {
            m_mission.Update(seen.p_W, dt);
            m_target_W = m_mission.Target();
            m_heightDes = m_mission.Target().z;
        }

        sim::AttitudeSetpoint wanted = setpoint;
        if (m_positionHold && !m_touching)
        {
            const sim::TiltSetpoint tilt = sim::ComputeTiltSetpoint(m_target_W,
                seen.p_W, seen.v_W, sim::ToEulerZYX(seen.q_WB).yaw, m_p.position);
            wanted.roll = tilt.roll;
            wanted.pitch = tilt.pitch;
        }

        const sim::Vec3 omegaDes_B = sim::ComputeRateSetpoint(wanted, seen.q_WB, m_p.attitude);

        sim::MixerCommand command;
        command.thrust = m_altitude.Update(m_heightDes, seen.p_W.z, seen.v_W.z,
            seen.q_WB, m_p.body.mass, dt);
        command.torque_B = sim::ComputeRateTorque(omegaDes_B, seen.omega_B, m_p.rate);

        const sim::MixerResult mixed = sim::Mix(command, m_p.motor);
        m_saturated = mixed.saturated;
        commanded = mixed.speeds;
    }
    else
    {
        m_altitude.Reset();                // no integral build-up while disarmed
    }

    const sim::MotorSpeeds& actual = m_motors.Update(commanded, dt, m_p.motor);
    sim::BodyInput input = sim::ComputeMotorInput(actual, m_p.motor);

    if (m_dragOn)
    {
        const sensors::Truth t = MakeTruth(m_state, m_lastAccel_W);
        const sensors::Triple drag_B = sensors::WorldToBody(
            { -m_p.drag * m_state.v_W.x, -m_p.drag * m_state.v_W.y, -m_p.drag * m_state.v_W.z },
            t.roll, t.pitch, t.yaw);
        input.force_B = input.force_B + sim::Vec3{ drag_B.x, drag_B.y, drag_B.z };
    }

    // Physics uses the TRUE state.
    const sim::GroundContact contact = sim::ComputeGroundContact(m_state, m_p.ground);
    const sim::ObstacleContact bump = sim::ComputeObstacleContact(m_state, m_scene.boxes, m_p.ground);
    input.force_B = input.force_B + contact.input.force_B + bump.input.force_B;
    input.torque_B = input.torque_B + contact.input.torque_B + bump.input.torque_B;
    m_touching = contact.touching || bump.onTop;
    if (bump.hit) m_hitObstacle = true;

    const sim::Vec3 vBefore_W = m_state.v_W;
    m_state = sim::Step(m_state, m_p.body, input, dt, sim::IntegratorType::RK4);
    m_lastAccel_W = (m_state.v_W - vBefore_W) * (1.0 / dt);

    m_time += dt;
    if (m_time >= m_nextSample)
    {
        Record();
        m_nextSample += 0.05;              // 20 Hz
    }
}

void Simulation::Record()
{
    const double none = std::numeric_limits<double>::quiet_NaN();   // gap in the graph
    const double deg = 57.29577951308232;
    const sim::EulerZYX a = sim::ToEulerZYX(m_state.q_WB);
    const sim::EulerZYX b = sim::ToEulerZYX(m_estimated.q_WB);
    const sim::Vec3& p = m_state.p_W;
    const sim::Vec3& e = m_estimated.p_W;

    // Same order as enum Channel.
    m_history.Add({ m_time,
        p.x, e.x, m_positionHold ? m_target_W.x : none,
        p.y, e.y, m_positionHold ? m_target_W.y : none,
        p.z, e.z, m_armed ? m_heightDes : none,
        a.roll * deg, b.roll * deg,
        a.pitch * deg, b.pitch * deg,
        a.yaw * deg, b.yaw * deg });
}