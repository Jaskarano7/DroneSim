#include "sim/Simulation.h"

namespace
{
    const double kTakeoffHeight = 1.0;   // [m]
    const double kClimbRate = 0.5;       // [m/s]
    const double kTargetSpeed = 1.0;     // [m/s]
    const double kTiltAngle = 0.35;      // [rad]
    const double kYawRate = 1.0;         // [rad/s]
    const double kDragCoeff = 1.2;       // [N per m/s], made up
    const sim::MotorSpeeds kMotorsOff{ 0.0, 0.0, 0.0, 0.0 };

    // Made-up, plausible numbers for a small quad. They are NOT measured.
    sim::RigidBodyParams MakeParams()
    {
        sim::RigidBodyParams p;
        p.mass = 1.2;
        p.gravity_W = sim::Vec3{ 0.0, 0.0, -9.81 };
        p.inertia_B = sim::Vec3{ 0.012, 0.012, 0.022 };
        return p;
    }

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
    m_params(MakeParams()),
    m_mission({ { 3.0, 0.0, 1.5 }, { 3.0, 3.0, 2.0 }, { 0.0, 3.0, 1.5 }, { 0.0, 0.0, 1.0 } }),
    m_boxes{ { sim::Vec3{ 2.6, 1.2, 0.0 }, sim::Vec3{ 3.4, 1.8, 1.0 } },
             { sim::Vec3{ 1.25, 1.25, 0.0 }, sim::Vec3{ 1.75, 1.75, 2.5 } },
             { sim::Vec3{ 1.0, 4.2, 0.0 }, sim::Vec3{ 2.0, 4.6, 2.0 } } }
{
    Reset();
}

// Back to standing on the ground. Drag and estimate switches are kept.
void Simulation::Reset()
{
    m_logger.Stop();                       // a reset would be a jump in the data

    m_state = sim::RigidBodyState{};
    m_state.p_W = sim::Vec3{ 0.0, 0.0, sim::RestHeight(m_ground, m_params.mass) };
    m_motors.Reset(kMotorsOff);
    m_altitude.Reset();
    m_armed = false;
    m_touching = true;
    m_hitObstacle = false;
    m_positionHold = false;
    m_mission.Stop();
    m_target_W = m_state.p_W;
    m_heightDes = kTakeoffHeight;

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
        else if (m_armed && !m_touching)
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
        if (m_armed && !m_touching && m_positionHold && !m_mission.Active())
            m_target_W.x += 1.0;
        break;
    case Action::Reset:
        Reset();
        break;
    }
}

void Simulation::Update(const PilotInput& in, double frameTime)
{
    // ---- arm / disarm ----
    if (!m_armed && in.up)
    {
        m_armed = true;
        m_altitude.Reset();
        m_heightDes = kTakeoffHeight;
    }
    if (m_armed && m_touching && in.down) m_armed = false;
    if (!m_armed) m_mission.Stop();

    // ---- wanted height ----
    if (in.up)   m_heightDes += kClimbRate * frameTime;
    if (in.down) m_heightDes -= kClimbRate * frameTime;
    if (in.holdHeight) m_heightDes = SeenPosition().z;
    if (m_heightDes < 0.0) m_heightDes = 0.0;

    if (in.reset) Reset();

    // ---- wanted angles and yaw rate ----
    sim::AttitudeSetpoint setpoint;        // zero: level, not turning
    if (in.yawLeft)  setpoint.yawRate += kYawRate;
    if (in.yawRight) setpoint.yawRate -= kYawRate;

    if (!m_positionHold)
    {
        if (in.right)   setpoint.roll += kTiltAngle;
        if (in.left)    setpoint.roll -= kTiltAngle;
        if (in.forward) setpoint.pitch += kTiltAngle;
        if (in.back)    setpoint.pitch -= kTiltAngle;
    }
    else if (!m_armed || m_touching)
    {
        m_target_W = SeenPosition();
    }
    else if (!m_mission.Active())
    {
        // Move the target relative to the drone's heading.
        const double yaw = sim::ToEulerZYX(m_flyOnEstimate ? m_estimated.q_WB : m_state.q_WB).yaw;
        const double move = kTargetSpeed * frameTime;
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

bool Simulation::CanDo(Action action) const
{
    const bool flying = m_armed && !m_touching;
    switch (action)
    {
    case Action::ToggleMission:
        return m_mission.Active() || flying;
    case Action::StepTarget:
        return flying && m_positionHold && !m_mission.Active();
    default:
        return true;
    }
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
                seen.p_W, seen.v_W, sim::ToEulerZYX(seen.q_WB).yaw, m_positionParams);
            wanted.roll = tilt.roll;
            wanted.pitch = tilt.pitch;
        }

        const sim::Vec3 omegaDes_B = sim::ComputeRateSetpoint(wanted, seen.q_WB, m_attitudeParams);

        sim::MixerCommand command;
        command.thrust = m_altitude.Update(m_heightDes, seen.p_W.z, seen.v_W.z,
            seen.q_WB, m_params.mass, dt);
        command.torque_B = sim::ComputeRateTorque(omegaDes_B, seen.omega_B, m_rateParams);

        const sim::MixerResult mixed = sim::Mix(command, m_motorParams);
        m_saturated = mixed.saturated;
        commanded = mixed.speeds;
    }
    else
    {
        m_altitude.Reset();                // no integral build-up while disarmed
    }

    const sim::MotorSpeeds& actual = m_motors.Update(commanded, dt, m_motorParams);
    sim::BodyInput input = sim::ComputeMotorInput(actual, m_motorParams);

    if (m_dragOn)
    {
        const sensors::Truth t = MakeTruth(m_state, m_lastAccel_W);
        const sensors::Triple drag_B = sensors::WorldToBody(
            { -kDragCoeff * m_state.v_W.x, -kDragCoeff * m_state.v_W.y, -kDragCoeff * m_state.v_W.z },
            t.roll, t.pitch, t.yaw);
        input.force_B = input.force_B + sim::Vec3{ drag_B.x, drag_B.y, drag_B.z };
    }

    // Physics uses the TRUE state.
    const sim::GroundContact contact = sim::ComputeGroundContact(m_state, m_ground);
    const sim::ObstacleContact bump = sim::ComputeObstacleContact(m_state, m_boxes, m_ground);
    input.force_B = input.force_B + contact.input.force_B + bump.input.force_B;
    input.torque_B = input.torque_B + contact.input.torque_B + bump.input.torque_B;
    m_touching = contact.touching || bump.onTop;
    if (bump.hit) m_hitObstacle = true;

    const sim::Vec3 vBefore_W = m_state.v_W;
    m_state = sim::Step(m_state, m_params, input, dt, sim::IntegratorType::RK4);
    m_lastAccel_W = (m_state.v_W - vBefore_W) * (1.0 / dt);
}