#include "app/Window.h"
#include "graphics/Renderer.h"
#include "graphics/DebugDraw.h"
#include "graphics/Camera.h"
#include "graphics/Mesh.h"
#include "graphics/MeshRenderer.h"
#include "graphics/DroneModel.h"
#include "graphics/PoseToMatrix.h"

#include "drone/Mixer.h"
#include "drone/MotorLag.h"
#include "drone/QuadMotors.h"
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
		sim::RigidBodyState state = MakeInitialState();
		sim::MotorLag motors(0.05);                      // lag time 0.05 s
		motors.Reset(HoverSpeeds(params, motorParams));
		sim::FixedStepper stepper;                       // dt = 0.002 s
		const sim::IntegratorType integrator = sim::IntegratorType::RK4;

		double thrustFraction = 1.0;                     // thrust as a fraction of weight
		const double torqueMag = 0.03;                   // [N*m] while a torque key is held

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

			// ---- keyboard -> wanted thrust and torque ----
			if (keyDown(VK_UP))   thrustFraction += 0.5 * frameTime;
			if (keyDown(VK_DOWN)) thrustFraction -= 0.5 * frameTime;
			if (keyDown('H'))     thrustFraction = 1.0;
			if (thrustFraction < 0.0) thrustFraction = 0.0;
			if (thrustFraction > 2.0) thrustFraction = 2.0;

			if (keyDown('R'))
			{
				state = MakeInitialState();
				motors.Reset(HoverSpeeds(params, motorParams));
				thrustFraction = 1.0;
			}

			sim::MixerCommand command;
			command.thrust = thrustFraction * params.mass * 9.81;

			if (keyDown('D')) command.torque_B.x += torqueMag;   // +roll: right side down
			if (keyDown('A')) command.torque_B.x -= torqueMag;
			if (keyDown('W')) command.torque_B.y += torqueMag;   // +pitch: nose down
			if (keyDown('S')) command.torque_B.y -= torqueMag;
			if (keyDown('E')) command.torque_B.z += torqueMag;   // +yaw: counter-clockwise
			if (keyDown('Q')) command.torque_B.z -= torqueMag;

			// ---- wanted thrust and torque -> motor speed commands ----
			const sim::MixerResult mixed = sim::Mix(command, motorParams);

			// ---- physics: fixed timesteps ----
			stepper.Advance(frameTime, [&](double dt)
				{
					const sim::MotorSpeeds& actual = motors.Update(mixed.speeds, dt, motorParams);
					const sim::BodyInput input = sim::ComputeMotorInput(actual, motorParams);
					state = sim::Step(state, params, input, dt, integrator);
				});

			// ---- telemetry in the window title (every 10th frame) ----
			if (++frameCounter % 10 == 0)
			{
				const sim::MotorSpeeds& w = motors.Speeds();
				char title[256];
				std::snprintf(title, sizeof(title),
					"DroneSim | z %.2f m | speed %.2f m/s | rate %.2f rad/s | FL %.0f RL %.0f RR %.0f FR %.0f rad/s%s",
					state.p_W.z, sim::Length(state.v_W), sim::Length(state.omega_B),
					w[0], w[1], w[2], w[3], mixed.saturated ? " | SATURATED" : "");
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