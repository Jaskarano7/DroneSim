#include "app/Window.h"
#include "graphics/Renderer.h"
#include "graphics/DebugDraw.h"
#include "graphics/Camera.h"
#include "graphics/Mesh.h"
#include "graphics/MeshRenderer.h"
#include "graphics/DroneModel.h"
#include "graphics/PoseToMatrix.h"

#include "drone/AltitudeController.h"
#include "drone/AttitudeController.h"
#include "drone/Mixer.h"
#include "drone/MotorLag.h"
#include "drone/QuadMotors.h"
#include "drone/RateController.h"
#include "math/Pose.h"
#include "physics/Integrator.h"
#include "physics/RigidBody.h"
#include "sensors/Estimator.h"
#include "sim/FixedStepper.h"

#include <windows.h>

#include <chrono>
#include <cmath>
#include <cstdio>
#include <exception>

namespace
{
	// Made-up, plausible numbers for a small quad. They are NOT measured.
	sim::RigidBodyParams MakeParams()
	{
		sim::RigidBodyParams p;
		p.mass = 1.2;                                   // [kg]
		p.gravity_W = sim::Vec3{ 0.0, 0.0, -9.81 };     // [m/s^2]
		p.inertia_B = sim::Vec3{ 0.012, 0.012, 0.022 }; // (Ixx, Iyy, Izz) [kg*m^2]
		return p;
	}

	sim::RigidBodyState MakeInitialState()
	{
		sim::RigidBodyState s;
		s.p_W = sim::Vec3{ 0.0, 0.0, 1.0 };   // 1 m above the origin, level, at rest
		return s;
	}

	// All four motors already spinning at the hover speed [rad/s]
	sim::MotorSpeeds HoverSpeeds(const sim::RigidBodyParams& body, const sim::QuadMotorParams& motor)
	{
		const double w = std::sqrt(body.mass * 9.81 / 4.0 / motor.k_T);
		return { w, w, w, w };
	}

	// What the sensors are allowed to look at.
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

	// ZYX Euler angles [rad] -> q_WB
	sim::Quat QuatFromEuler(double roll, double pitch, double yaw)
	{
		const double cr = std::cos(roll / 2), sr = std::sin(roll / 2);
		const double cp = std::cos(pitch / 2), sp = std::sin(pitch / 2);
		const double cy = std::cos(yaw / 2), sy = std::sin(yaw / 2);

		sim::Quat q;
		q.w = cr * cp * cy + sr * sp * sy;
		q.x = sr * cp * cy - cr * sp * sy;
		q.y = cr * sp * cy + sr * cp * sy;
		q.z = cr * cp * sy - sr * sp * cy;
		return q;
	}

	sim::RigidBodyState ToState(const sensors::Estimate& e)
	{
		sim::RigidBodyState s;
		s.p_W = sim::Vec3{ e.p_W.x, e.p_W.y, e.p_W.z };
		s.v_W = sim::Vec3{ e.v_W.x, e.v_W.y, e.v_W.z };
		s.q_WB = QuatFromEuler(e.roll, e.pitch, e.yaw);
		s.omega_B = sim::Vec3{ e.omega_B.x, e.omega_B.y, e.omega_B.z };
		return s;
	}
}

int WINAPI WinMain(HINSTANCE hInstance, HINSTANCE, LPSTR, int)
{
	try
	{
		Window    window(hInstance, L"DroneSim", 1280, 720);
		Renderer  renderer(window.GetHandle(), window.GetWidth(), window.GetHeight());
		DebugDraw debug(renderer.GetDevice(), renderer.GetContext());
		Camera    camera;

		MeshRenderer meshRenderer(renderer.GetDevice(), renderer.GetContext());
		DroneModel droneModel(renderer.GetDevice());

		const float clearColor[4] = { 0.08f, 0.10f, 0.14f, 1.0f };

		// ---- simulation ----
		const sim::RigidBodyParams params = MakeParams();
		const sim::QuadMotorParams motorParams;
		const sim::RateControllerParams rateParams;
		const sim::AttitudeControllerParams attitudeParams;
		sim::AltitudeController altitude;
		sim::RigidBodyState state = MakeInitialState();
		sim::MotorLag motors(0.05);                      // lag time 0.05 s
		motors.Reset(HoverSpeeds(params, motorParams));
		sim::FixedStepper stepper;                       // dt = 0.002 s
		const sim::IntegratorType integrator = sim::IntegratorType::RK4;

		// ---- sensors and estimation ----
		sensors::SensorSuite sensorSuite(1);
		sensors::Estimator estimator;
		estimator.Reset({ state.p_W.x, state.p_W.y, state.p_W.z });
		estimator.CalibrateGyro(sensorSuite, MakeTruth(state, sim::Vec3{ 0.0, 0.0, 0.0 }));
		sim::RigidBodyState estimated = state;
		sim::Vec3 lastAccel_W{ 0.0, 0.0, 0.0 };          // [m/s^2]
		bool flyOnEstimate = false;
		bool dragOn = false;
		const double dragCoeff = 1.2;                    // [N per m/s], made up

		double heightDes = 1.0;                          // [m]
		const double climbRate = 0.5;                    // [m/s] target speed while a key is held
		const double tiltAngle = 0.35;                   // [rad] while a key is held
		const double yawRate = 1.0;                      // [rad/s] while a key is held
		bool saturated = false;

		// Keys only count while our window has the keyboard focus.
		auto keyDown = [&](int vk)
			{
				return GetForegroundWindow() == window.GetHandle() && (GetAsyncKeyState(vk) & 0x8000) != 0;
			};
		bool wasF = false;
		bool wasG = false;

		using Clock = std::chrono::steady_clock;
		Clock::time_point lastTime = Clock::now();
		int frameCounter = 0;

		while (window.PumpMessages())
		{
			if (window.ConsumeResized())
				renderer.Resize(window.GetWidth(), window.GetHeight());

			// Camera controls: left-drag orbit, right-drag pan, wheel zoom.
			const Window::MouseState mouse = window.ConsumeMouse();
			if (mouse.left)  camera.Orbit(mouse.dx, mouse.dy);
			if (mouse.right) camera.Pan(mouse.dx, mouse.dy);
			if (mouse.wheel != 0.0f) camera.Zoom(mouse.wheel);

			// ---- real frame time [s] ----
			const Clock::time_point now = Clock::now();
			const double frameTime = std::chrono::duration<double>(now - lastTime).count();
			lastTime = now;

			// ---- switches: act once per key press ----
			const bool isF = keyDown('F');
			const bool isG = keyDown('G');
			if (isF && !wasF) flyOnEstimate = !flyOnEstimate;
			if (isG && !wasG) dragOn = !dragOn;
			wasF = isF;
			wasG = isG;

			// ---- keyboard -> wanted height, angles and yaw rate ----
			if (keyDown(VK_UP))   heightDes += climbRate * frameTime;
			if (keyDown(VK_DOWN)) heightDes -= climbRate * frameTime;
			if (keyDown('H'))     heightDes = flyOnEstimate ? estimated.p_W.z : state.p_W.z;
			if (heightDes < 0.2)  heightDes = 0.2;

			if (keyDown('R'))
			{
				state = MakeInitialState();
				motors.Reset(HoverSpeeds(params, motorParams));
				altitude.Reset();
				heightDes = 1.0;
				sensorSuite = sensors::SensorSuite(1);
				estimator.Reset({ state.p_W.x, state.p_W.y, state.p_W.z });
				estimator.CalibrateGyro(sensorSuite, MakeTruth(state, sim::Vec3{ 0.0, 0.0, 0.0 }));
				estimated = state;
				lastAccel_W = sim::Vec3{ 0.0, 0.0, 0.0 };
			}

			sim::AttitudeSetpoint setpoint;   // zero when no key is held: level, not turning

			if (keyDown('D')) setpoint.roll += tiltAngle;      // right side down
			if (keyDown('A')) setpoint.roll -= tiltAngle;
			if (keyDown('W')) setpoint.pitch += tiltAngle;     // nose down
			if (keyDown('S')) setpoint.pitch -= tiltAngle;
			if (keyDown('E')) setpoint.yawRate += yawRate;     // counter-clockwise
			if (keyDown('Q')) setpoint.yawRate -= yawRate;

			// ---- fixed timesteps: sensors -> estimator -> controllers -> mixer -> motors -> physics ----
			stepper.Advance(frameTime, [&](double dt)
				{
					const sensors::Readings readings = sensorSuite.Sample(MakeTruth(state, lastAccel_W));
					estimated = ToState(estimator.Update(readings, dt));

					// The controllers see only this.
					const sim::RigidBodyState& seen = flyOnEstimate ? estimated : state;

					const sim::Vec3 omegaDes_B =
						sim::ComputeRateSetpoint(setpoint, seen.q_WB, attitudeParams);

					sim::MixerCommand command;
					command.thrust = altitude.Update(heightDes, seen.p_W.z, seen.v_W.z,
						seen.q_WB, params.mass, dt);
					command.torque_B = sim::ComputeRateTorque(omegaDes_B, seen.omega_B, rateParams);

					const sim::MixerResult mixed = sim::Mix(command, motorParams);
					saturated = mixed.saturated;

					const sim::MotorSpeeds& actual = motors.Update(mixed.speeds, dt, motorParams);
					sim::BodyInput input = sim::ComputeMotorInput(actual, motorParams);

					// Air drag: F_W = -c * v_W, turned into the body frame.
					if (dragOn)
					{
						const sensors::Truth t = MakeTruth(state, lastAccel_W);
						const sensors::Triple drag_B = sensors::WorldToBody(
							{ -dragCoeff * state.v_W.x, -dragCoeff * state.v_W.y, -dragCoeff * state.v_W.z },
							t.roll, t.pitch, t.yaw);
						input.force_B = input.force_B + sim::Vec3{ drag_B.x, drag_B.y, drag_B.z };
					}

					const sim::Vec3 vBefore_W = state.v_W;
					state = sim::Step(state, params, input, dt, integrator);
					lastAccel_W = (state.v_W - vBefore_W) * (1.0 / dt);
				});

			// ---- telemetry in the window title (every 10th frame) ----
			if (++frameCounter % 10 == 0)
			{
				const sim::EulerZYX t = sim::ToEulerZYX(state.q_WB);
				const sim::EulerZYX e = sim::ToEulerZYX(estimated.q_WB);
				char title[256];
				std::snprintf(title, sizeof(title),
					"FLY:%s drag:%s | roll T %.2f E %.2f | pitch T %.2f E %.2f | yaw T %.2f E %.2f | z T %.2f E %.2f want %.2f%s",
					flyOnEstimate ? "EST" : "TRUE", dragOn ? "ON" : "OFF",
					t.roll, e.roll, t.pitch, e.pitch, t.yaw, e.yaw,
					state.p_W.z, estimated.p_W.z, heightDes,
					saturated ? " | SAT" : "");
				SetWindowTextA(window.GetHandle(), title);
			}

			const float aspect = static_cast<float>(window.GetWidth()) /
				static_cast<float>(window.GetHeight());

			renderer.BeginFrame(clearColor);

			debug.Grid(20, 1.0f);   // 40 m x 40 m grid, 1 m cells
			debug.Axes(1.0f);       // 1 m axes at the origin

			DirectX::XMMATRIX view = camera.View();
			DirectX::XMMATRIX proj = camera.Proj(aspect);
			meshRenderer.BeginFrame(view * proj, { 0.4f, 0.3f, -1.0f });

			sim::Pose pose;
			pose.p_W = state.p_W;
			pose.q_WB = state.q_WB;
			droneModel.Draw(meshRenderer, PoseToXMMatrix(pose));

			// The estimate, drawn 1 m to the left so both are visible.
			sim::Pose estimatePose;
			estimatePose.p_W = estimated.p_W + sim::Vec3{ 0.0, 1.0, 0.0 };
			estimatePose.q_WB = estimated.q_WB;
			droneModel.Draw(meshRenderer, PoseToXMMatrix(estimatePose));

			debug.Flush(camera.View() * camera.Proj(aspect));

			renderer.EndFrame();
		}
	}
	catch (const std::exception& e)
	{
		MessageBoxA(nullptr, e.what(), "DroneSim error", MB_OK | MB_ICONERROR);
		return -1;
	}

	return 0;
}