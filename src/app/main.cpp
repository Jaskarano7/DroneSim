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

			// ---- keyboard -> wanted height, angles and yaw rate ----
			if (keyDown(VK_UP))   heightDes += climbRate * frameTime;
			if (keyDown(VK_DOWN)) heightDes -= climbRate * frameTime;
			if (keyDown('H'))     heightDes = state.p_W.z;
			if (heightDes < 0.2)  heightDes = 0.2;

			if (keyDown('R'))
			{
				state = MakeInitialState();
				motors.Reset(HoverSpeeds(params, motorParams));
				altitude.Reset();
				heightDes = 1.0;
			}

			sim::AttitudeSetpoint setpoint;   // zero when no key is held: level, not turning

			if (keyDown('D')) setpoint.roll += tiltAngle;      // right side down
			if (keyDown('A')) setpoint.roll -= tiltAngle;
			if (keyDown('W')) setpoint.pitch += tiltAngle;     // nose down
			if (keyDown('S')) setpoint.pitch -= tiltAngle;
			if (keyDown('E')) setpoint.yawRate += yawRate;     // counter-clockwise
			if (keyDown('Q')) setpoint.yawRate -= yawRate;

			// ---- fixed timesteps: controllers -> mixer -> motors -> physics ----
			stepper.Advance(frameTime, [&](double dt)
				{
					const sim::Vec3 omegaDes_B =
						sim::ComputeRateSetpoint(setpoint, state.q_WB, attitudeParams);

					sim::MixerCommand command;
					command.thrust = altitude.Update(heightDes, state.p_W.z, state.v_W.z,
						state.q_WB, params.mass, dt);
					command.torque_B = sim::ComputeRateTorque(omegaDes_B, state.omega_B, rateParams);

					const sim::MixerResult mixed = sim::Mix(command, motorParams);
					saturated = mixed.saturated;

					const sim::MotorSpeeds& actual = motors.Update(mixed.speeds, dt, motorParams);
					const sim::BodyInput input = sim::ComputeMotorInput(actual, motorParams);
					state = sim::Step(state, params, input, dt, integrator);
				});

			// ---- telemetry in the window title (every 10th frame) ----
			if (++frameCounter % 10 == 0)
			{
				const sim::EulerZYX angle = sim::ToEulerZYX(state.q_WB);
				char title[256];
				std::snprintf(title, sizeof(title),
					"DroneSim | z %.2f (want %.2f) m | vz %.2f m/s | F_i %.2f N | roll %.2f pitch %.2f rad%s",
					state.p_W.z, heightDes, state.v_W.z, altitude.Integral(),
					angle.roll, angle.pitch,
					saturated ? " | SATURATED" : "");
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